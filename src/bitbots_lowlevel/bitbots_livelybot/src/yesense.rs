//! Parser of the Yesense IMU output protocol (original `YesenseDriver::spin` and `analysis_data.cpp`).
//!
//! Frame: `0x59 0x53`, TID (u16), payload length (u8), payload, CK1, CK2. CK1 is the sum of the TID, length and
//! payload bytes, CK2 the sum of the running CK1 values (both mod 256). The payload is a sequence of data items
//! (id, length, data). NMEA sentences (`$...\r`) between the frames are skipped.
//!
//! The decoded values persist between frames (like the global `g_output_info` of the original), so a frame without
//! e.g. Euler angles keeps the previous ones.

/// Values used for the IMU message (`protocol_info_t`); units as sent by the IMU
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuValues {
    /// m/s²
    pub accel: [f32; 3],
    /// deg/s
    pub gyro: [f32; 3],
    /// deg
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
    pub quaternion: [f32; 4],
    /// °C
    pub temperature: f32,
}

const NOT_MAG_DATA_FACTOR: f32 = 0.000001;
const IMU_TEMP_FACTOR: f32 = 0.01;

/// Data ids with their payload lengths, as checked by `parse_data_by_id`. Ids that are not listed (and items with
/// another length) are skipped byte by byte like in the original.
const KNOWN_ITEMS: [(u8, usize); 20] = [
    (0x01, 2),  // IMU temperature
    (0x02, 2),  // second IMU temperature
    (0x11, 12), // free acceleration
    (0x12, 12), // speed increment
    (0x18, 12), // second IMU acceleration
    (0x28, 12), // second IMU angular velocity
    (0x42, 16), // quaternion increment
    (0x10, 12), // acceleration
    (0x20, 12), // angular velocity
    (0x30, 12), // magnetic field (normalized)
    (0x31, 12), // magnetic field (raw)
    (0x40, 12), // Euler angles (pitch, roll, yaw)
    (0x41, 16), // quaternion
    (0x68, 20), // location
    (0x70, 12), // speed
    (0x80, 1),  // status
    (0xc0, 45), // GNSS master
    (0xf0, 6),  // GNSS slave
    (0x51, 4),  // sample timestamp
    (0x52, 4),  // data ready timestamp
];

fn i32_at(d: &[u8], i: usize) -> i32 {
    i32::from_le_bytes([d[i], d[i + 1], d[i + 2], d[i + 3]])
}

fn scaled3(d: &[u8]) -> [f32; 3] {
    [0, 4, 8].map(|o| i32_at(d, o) as f32 * NOT_MAG_DATA_FACTOR)
}

impl ImuValues {
    /// Applies one data item; returns false if the id is unknown or the length does not match
    fn apply(&mut self, id: u8, data: &[u8]) -> bool {
        if !KNOWN_ITEMS.contains(&(id, data.len())) {
            return false;
        }
        match id {
            0x01 => self.temperature = u16::from_le_bytes([data[0], data[1]]) as f32 * IMU_TEMP_FACTOR,
            0x10 => self.accel = scaled3(data),
            0x20 => self.gyro = scaled3(data),
            0x40 => {
                let [pitch, roll, yaw] = scaled3(data);
                (self.pitch, self.roll, self.yaw) = (pitch, roll, yaw);
            }
            0x41 => self.quaternion = [0, 4, 8, 12].map(|o| i32_at(data, o) as f32 * NOT_MAG_DATA_FACTOR),
            _ => {}
        }
        true
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Header1,
    Header2,
    TidLow,
    TidHigh,
    Length,
    Message,
    ChecksumLow,
    ChecksumHigh,
    Nmea,
}

/// Events of the parser
#[derive(Debug, Clone, PartialEq)]
pub enum Event {
    /// A complete frame was received; the values contain everything received so far
    Frame(ImuValues),
    /// The TID jumped (frames were lost)
    FramesLost { previous: u16, current: u16 },
    /// A frame with a wrong checksum was dropped
    ChecksumError { tid: u16 },
}

pub struct Parser {
    state: State,
    ck1: u8,
    ck2: u8,
    tid: u16,
    prev_tid: u16,
    remaining: usize,
    message: Vec<u8>,
    nmea_len: usize,
    values: ImuValues,
}

impl Default for Parser {
    fn default() -> Self {
        Self {
            state: State::Header1,
            ck1: 0,
            ck2: 0,
            tid: 0,
            prev_tid: 0,
            remaining: 0,
            message: Vec::with_capacity(256),
            nmea_len: 0,
            values: ImuValues::default(),
        }
    }
}

impl Parser {
    fn checksum(&mut self, b: u8) {
        self.ck1 = self.ck1.wrapping_add(b);
        self.ck2 = self.ck2.wrapping_add(self.ck1);
    }

    fn reset(&mut self) {
        self.state = State::Header1;
        self.ck1 = 0;
        self.ck2 = 0;
        self.remaining = 0;
        self.message.clear();
    }

    pub fn push(&mut self, bytes: &[u8], mut on_event: impl FnMut(Event)) {
        for &b in bytes {
            match self.state {
                State::Header1 => {
                    if b == 0x59 {
                        self.state = State::Header2;
                    } else if b == b'$' {
                        self.state = State::Nmea;
                        self.nmea_len = 1;
                    }
                }
                State::Nmea => {
                    // NMEA sentences are skipped until their end (or anything that is not printable)
                    self.nmea_len += 1;
                    let end = b == b'\r' || !(b.is_ascii_graphic() || b == b'\n') || self.nmea_len >= 1024;
                    // The sentence id (5 characters after `$`) consists of letters
                    let invalid_id = self.nmea_len <= 6 && !b.is_ascii_alphabetic();
                    if end || invalid_id {
                        self.state = State::Header1;
                    }
                }
                State::Header2 => {
                    if b == 0x53 {
                        self.ck1 = 0;
                        self.ck2 = 0;
                        self.message.clear();
                        self.state = State::TidLow;
                    } else if b == 0x59 {
                        // A repeated first header byte may start the frame (the original lost the frame here)
                    } else {
                        self.state = State::Header1;
                    }
                }
                State::TidLow => {
                    self.checksum(b);
                    self.tid = b as u16;
                    self.state = State::TidHigh;
                }
                State::TidHigh => {
                    self.checksum(b);
                    self.tid |= (b as u16) << 8;
                    if self.prev_tid != 0 && self.tid > self.prev_tid && self.prev_tid != self.tid - 1 {
                        on_event(Event::FramesLost { previous: self.prev_tid, current: self.tid });
                    }
                    self.prev_tid = self.tid;
                    self.state = State::Length;
                }
                State::Length => {
                    self.checksum(b);
                    self.remaining = b as usize;
                    self.state = if self.remaining == 0 { State::Header1 } else { State::Message };
                    if self.remaining == 0 {
                        self.reset();
                    }
                }
                State::Message => {
                    self.checksum(b);
                    self.message.push(b);
                    self.remaining -= 1;
                    if self.remaining == 0 {
                        self.state = State::ChecksumLow;
                    }
                }
                State::ChecksumLow => {
                    if b == self.ck1 {
                        self.state = State::ChecksumHigh;
                    } else {
                        on_event(Event::ChecksumError { tid: self.tid });
                        self.reset();
                    }
                }
                State::ChecksumHigh => {
                    if b == self.ck2 {
                        self.apply_payload();
                        on_event(Event::Frame(self.values));
                    } else {
                        on_event(Event::ChecksumError { tid: self.tid });
                    }
                    self.reset();
                }
            }
        }
    }

    /// Walks the data items of the payload: a valid item is skipped as a whole, otherwise the walk advances by one
    /// byte (like the original)
    fn apply_payload(&mut self) {
        let msg = std::mem::take(&mut self.message);
        let mut pos = 0;
        while pos + 2 <= msg.len() {
            let (id, len) = (msg[pos], msg[pos + 1] as usize);
            let end = pos + 2 + len;
            if end <= msg.len() && self.values.apply(id, &msg[pos + 2..end]) {
                pos = end;
            } else {
                pos += 1;
            }
        }
        self.message = msg;
    }
}

/// Encodes a frame (for tests and simulation of the IMU)
pub fn encode(tid: u16, payload: &[u8]) -> Vec<u8> {
    let mut body = tid.to_le_bytes().to_vec();
    body.push(payload.len() as u8);
    body.extend_from_slice(payload);
    let (mut ck1, mut ck2) = (0u8, 0u8);
    for &b in &body {
        ck1 = ck1.wrapping_add(b);
        ck2 = ck2.wrapping_add(ck1);
    }
    [vec![0x59, 0x53], body, vec![ck1, ck2]].concat()
}

/// Encodes a data item with three or four values (scaled by 1e6 like the IMU does)
pub fn item(id: u8, values: &[f64]) -> Vec<u8> {
    let mut out = vec![id, (values.len() * 4) as u8];
    for v in values {
        out.extend_from_slice(&((v * 1e6).round() as i32).to_le_bytes());
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_frames_and_skips_noise() {
        let payload = [
            item(0x10, &[0.1, -0.2, 9.81]),
            item(0x20, &[1.5, 0.0, -90.0]),
            vec![0x99, 0x01], // unknown item: skipped byte by byte
            item(0x40, &[2.0, -1.0, 45.0]),
            vec![0x01, 2, 0x10, 0x0A], // temperature 25.76 °C
        ]
        .concat();
        let frame = encode(7, &payload);
        let mut broken = frame.clone();
        let n = broken.len();
        broken[n - 1] ^= 0xff;
        let stream = [b"$GPGGA,123\r".to_vec(), broken, vec![0x00, 0x59], frame].concat();
        let mut parser = Parser::default();
        let mut events = Vec::new();
        parser.push(&stream, |e| events.push(e));
        assert!(matches!(events[0], Event::ChecksumError { tid: 7 }));
        let Event::Frame(v) = &events[1] else { panic!("{events:?}") };
        assert!((v.accel[2] - 9.81).abs() < 1e-5 && (v.gyro[2] + 90.0).abs() < 1e-5);
        assert_eq!((v.pitch, v.roll), (2.0, -1.0));
        assert!((v.yaw - 45.0).abs() < 1e-5);
        assert!((v.temperature - 25.76).abs() < 1e-4);
        assert_eq!(events.len(), 2);
    }

    #[test]
    fn values_persist_and_lost_frames_are_reported() {
        let mut parser = Parser::default();
        let mut events = Vec::new();
        parser.push(&encode(1, &item(0x40, &[0.0, 10.0, 0.0])), |e| events.push(e));
        parser.push(&encode(5, &item(0x10, &[0.0, 0.0, 1.0])), |e| events.push(e));
        assert_eq!(events[1], Event::FramesLost { previous: 1, current: 5 });
        let Event::Frame(v) = events[2] else { panic!() };
        assert_eq!((v.roll, v.accel[2]), (10.0, 1.0));
    }
}
