//! Serial protocol between the PC and the livelybot CAN boards (CAN over USB CDC).
//!
//! Frame layout (little endian, packed), as in the original `serial_struct.h`:
//!
//! | byte | field |
//! |---|---|
//! | 0 | start of frame `0xF7` |
//! | 1 | command / mode id |
//! | 2..4 | payload length |
//! | 4 | CRC-8 over bytes 1..4 (initial value `0xFF`) |
//! | 5..7 | CRC-16 (CCITT) over the payload (initial value `0xFFFF`) |
//! | 7.. | payload (at most [`MAX_PAYLOAD`] bytes) |

/// Maximum payload of a frame (`CDC_TR_MESSAGE_DATA_LEN`)
pub const MAX_PAYLOAD: usize = 256;
/// Start of frame byte
pub const SOF: u8 = 0xF7;
/// Header length (start, command, length, CRC-8, CRC-16)
pub const HEADER_LEN: usize = 7;

/// Command / mode ids
pub mod cmd {
    pub const POSITION: u8 = 0x80;
    pub const VELOCITY: u8 = 0x81;
    pub const TORQUE: u8 = 0x82;
    pub const VOLTAGE: u8 = 0x83;
    pub const CURRENT: u8 = 0x84;
    pub const TIME_OUT: u8 = 0x85;
    pub const POS_VEL_TQE: u8 = 0x90;
    pub const POS_VEL_TQE_KP_KD: u8 = 0x93;
    pub const POS_VEL_TQE_KP_KI_KD: u8 = 0x98;
    pub const POS_VEL_KP_KD: u8 = 0x9E;
    pub const POS_VEL_ACC: u8 = 0xAD;
    pub const POS_VEL_TQE_KP_KD2: u8 = 0xB0;
    pub const RESET_ZERO: u8 = 0x01;
    pub const CONF_WRITE: u8 = 0x02;
    pub const STOP: u8 = 0x03;
    pub const BRAKE: u8 = 0x04;
    pub const SET_NUM: u8 = 0x05;
    pub const MOTOR_STATE: u8 = 0x06;
    pub const CONF_LOAD: u8 = 0x07;
    pub const RESET: u8 = 0x08;
    pub const RUNZERO: u8 = 0x09;
    pub const MOTOR_STATE2: u8 = 0x0A;
    pub const MOTOR_VERSION: u8 = 0x0B;
    pub const FUN_V: u8 = 0x0C;
    pub const BOOTLOADER: u8 = 0x0D;
    pub const FDCAN_RESET: u8 = 0x0E;
}

/// Feature version of the protocol (newer motor firmware supports more fields and modes)
pub type FunVersion = u8;
pub const FUN_V1: FunVersion = 1;
pub const FUN_V2: FunVersion = 2;
pub const FUN_V3: FunVersion = 3;
pub const FUN_V4: FunVersion = 4;
pub const FUN_V5: FunVersion = 5;

/// Packs a firmware version like `COMBINE_VERSION`
pub const fn combine_version(major: u16, minor: u16, patch: u16) -> u16 {
    (major << 12) | (minor << 4) | patch
}

/// Position marking "no command" for a motor in a multi motor frame (`MOTOR_POSITION_UNSET`)
pub const POSITION_UNSET: i16 = i16::MIN;

/// CRC-8 (Dallas/Maxim, reflected polynomial 0x31), same table as the original `crc8.cc`
pub fn crc8(data: &[u8], init: u8) -> u8 {
    data.iter().fold(init, |crc, &b| CRC8_TABLE[(crc ^ b) as usize])
}

/// CRC-CCITT (reflected polynomial 0x8408, like the Linux `crc_ccitt`), same table as the original `crc16.cc`
pub fn crc16(data: &[u8], init: u16) -> u16 {
    data.iter().fold(init, |crc, &b| (crc >> 8) ^ CRC16_TABLE[((crc ^ b as u16) & 0xff) as usize])
}

const CRC8_TABLE: [u8; 256] = {
    let mut table = [0u8; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u8;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0x8C } else { crc >> 1 };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};

const CRC16_TABLE: [u16; 256] = {
    let mut table = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = i as u16;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0x8408 } else { crc >> 1 };
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};

/// The transmit buffer of one CAN port (`cdc_tr_message`).
///
/// Like the original, every port has a single buffer for all commands. It is only reset when the command changes,
/// so a command message keeps the entries of the previous message of the same command (e.g. the entries of
/// motors that are not part of the current joint command) until another command (e.g. the state poll) was sent.
#[derive(Clone)]
pub struct TxBuffer {
    cmd: u8,
    len: u16,
    data: [u8; MAX_PAYLOAD],
}

impl Default for TxBuffer {
    fn default() -> Self {
        Self { cmd: 0, len: 0, data: [0; MAX_PAYLOAD] }
    }
}

impl TxBuffer {
    pub fn cmd(&self) -> u8 {
        self.cmd
    }

    pub fn payload(&self) -> &[u8] {
        &self.data[..self.len as usize]
    }

    /// Switches to `cmd` with a payload of `len` bytes. Only if the command changes, the payload is initialized
    /// with `init` (like the `if (head.s.cmd != MODE_...)` blocks of the original).
    pub fn ensure(&mut self, cmd: u8, len: usize, init: impl FnOnce(&mut [u8])) {
        if self.cmd != cmd {
            assert!(len <= MAX_PAYLOAD, "payload of {len} bytes exceeds the frame size");
            self.cmd = cmd;
            self.len = len as u16;
            init(&mut self.data);
        }
    }

    /// Single byte commands (stop, state requests, ...): the first byte is cleared when switching, then set
    pub fn single(&mut self, cmd: u8, value: u8) {
        self.ensure(cmd, 1, |d| d[0] = 0);
        self.data[0] = value;
    }

    /// Sets a little endian i16 at `offset` of the payload
    pub fn set_i16(&mut self, offset: usize, value: i16) {
        self.data[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
    }

    pub fn data_mut(&mut self) -> &mut [u8; MAX_PAYLOAD] {
        &mut self.data
    }

    /// Encodes the frame (computing both CRCs, like `send_2`)
    pub fn encode(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(HEADER_LEN + self.len as usize);
        let len = self.len.to_le_bytes();
        out.extend_from_slice(&[SOF, self.cmd, len[0], len[1]]);
        out.push(crc8(&out[1..4], 0xFF));
        out.extend_from_slice(&crc16(self.payload(), 0xFFFF).to_le_bytes());
        out.extend_from_slice(self.payload());
        out
    }
}

/// A received frame with valid checksums
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub cmd: u8,
    pub payload: Vec<u8>,
}

/// Incremental parser of the received byte stream (`recv_1for6_42`).
///
/// Frames with a wrong CRC-8 or a payload larger than [`MAX_PAYLOAD`] are skipped by searching the next start of
/// frame after the rejected one; frames with a wrong CRC-16 are dropped.
#[derive(Default)]
pub struct FrameParser {
    buf: Vec<u8>,
    /// Frames dropped because of a checksum or length error
    pub errors: u64,
}

impl FrameParser {
    pub fn push(&mut self, bytes: &[u8], mut on_frame: impl FnMut(Frame)) {
        self.buf.extend_from_slice(bytes);
        let mut start = 0;
        loop {
            let Some(sof) = self.buf[start..].iter().position(|&b| b == SOF) else {
                start = self.buf.len();
                break;
            };
            let at = start + sof;
            if self.buf.len() < at + 5 {
                start = at;
                break;
            }
            let header = &self.buf[at..at + 5];
            let len = u16::from_le_bytes([header[2], header[3]]) as usize;
            if header[4] != crc8(&header[1..4], 0xFF) || len > MAX_PAYLOAD {
                self.errors += 1;
                start = at + 1;
                continue;
            }
            if self.buf.len() < at + HEADER_LEN + len {
                start = at;
                break;
            }
            let crc = u16::from_le_bytes([self.buf[at + 5], self.buf[at + 6]]);
            let payload = &self.buf[at + HEADER_LEN..at + HEADER_LEN + len];
            if crc == crc16(payload, 0xFFFF) {
                on_frame(Frame { cmd: header[1], payload: payload.to_vec() });
            } else {
                self.errors += 1;
            }
            start = at + HEADER_LEN + len;
        }
        self.buf.drain(..start);
    }
}

/// Feedback of one motor in a state reply
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RawState {
    pub id: u8,
    pub mode: u8,
    pub fault: u8,
    pub pos: i16,
    pub vel: i16,
    pub tqe: i16,
}

/// Motor states of a `MOTOR_STATE` (7 bytes per motor) or `MOTOR_STATE2` (9 bytes per motor) reply
pub fn parse_states(frame: &Frame) -> Vec<RawState> {
    let i16_at = |c: &[u8], o: usize| i16::from_le_bytes([c[o], c[o + 1]]);
    match frame.cmd {
        cmd::MOTOR_STATE => frame
            .payload
            .as_chunks::<7>()
            .0
            .iter()
            .map(|c| RawState { id: c[0], mode: 0, fault: 0, pos: i16_at(c, 1), vel: i16_at(c, 3), tqe: i16_at(c, 5) })
            .collect(),
        cmd::MOTOR_STATE2 => frame
            .payload
            .as_chunks::<9>()
            .0
            .iter()
            .map(|c| RawState {
                id: c[0],
                mode: c[1],
                fault: c[2],
                pos: i16_at(c, 3),
                vel: i16_at(c, 5),
                tqe: i16_at(c, 7),
            })
            .collect(),
        _ => Vec::new(),
    }
}

/// Firmware version of a motor (`cdc_rx_motor_version_s`)
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MotorVersion {
    pub id: u8,
    pub major: u8,
    pub minor: u8,
    pub patch: u8,
}

impl MotorVersion {
    pub fn combined(&self) -> u16 {
        combine_version(self.major as u16, self.minor as u16, self.patch as u16)
    }
}

/// Versions of a `MOTOR_VERSION` reply (4 bytes per motor)
pub fn parse_versions(frame: &Frame) -> Vec<MotorVersion> {
    frame
        .payload
        .as_chunks::<4>()
        .0
        .iter()
        .map(|c| MotorVersion { id: c[0], major: c[1], minor: c[2], patch: c[3] })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// First and last rows of the tables of the original `crc8.cc` and `crc16.cc`
    #[test]
    fn crc_tables_match_the_original() {
        assert_eq!(&CRC8_TABLE[..8], &[0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83]);
        assert_eq!(&CRC8_TABLE[248..], &[0xb6, 0xe8, 0x0a, 0x54, 0xd7, 0x89, 0x6b, 0x35]);
        assert_eq!(&CRC16_TABLE[..8], &[0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf]);
        assert_eq!(CRC16_TABLE[128], 0x8408);
        assert_eq!(&CRC16_TABLE[248..], &[0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78]);
        assert_eq!(crc16(&[], 0xFFFF), 0xFFFF);
    }

    #[test]
    fn frames_round_trip_and_resync() {
        let mut tx = TxBuffer::default();
        tx.single(cmd::MOTOR_STATE, 0x7f);
        let frame = tx.encode();
        assert_eq!(frame[..4], [SOF, cmd::MOTOR_STATE, 1, 0]);
        let mut parser = FrameParser::default();
        let mut got = Vec::new();
        // garbage, a frame with a broken CRC-16, a valid frame split in two pushes
        let mut broken = frame.clone();
        broken[7] ^= 1;
        let stream = [vec![0x00, SOF, 0x12], broken, frame.clone()].concat();
        let (a, b) = stream.split_at(6);
        parser.push(a, |f| got.push(f));
        parser.push(b, |f| got.push(f));
        assert_eq!(got, vec![Frame { cmd: cmd::MOTOR_STATE, payload: vec![0x7f] }]);
        assert!(parser.errors >= 1);
    }

    #[test]
    fn buffer_resets_only_when_the_command_changes() {
        let mut tx = TxBuffer::default();
        tx.ensure(cmd::POS_VEL_TQE_KP_KD2, 20, |d| d[..20].fill(0xAA));
        tx.set_i16(0, 5);
        tx.ensure(cmd::POS_VEL_TQE_KP_KD2, 20, |d| d[..20].fill(0x00));
        assert_eq!(tx.payload()[..3], [5, 0, 0xAA], "same command keeps the entries");
        tx.single(cmd::MOTOR_STATE, 0x7f);
        tx.ensure(cmd::POS_VEL_TQE_KP_KD2, 20, |d| d[..20].fill(0x00));
        assert_eq!(tx.payload()[..3], [0, 0, 0], "a different command in between resets them");
    }

    #[test]
    fn state_replies() {
        let f = Frame { cmd: cmd::MOTOR_STATE2, payload: vec![3, 1, 2, 0x10, 0x00, 0xff, 0xff, 0x01, 0x80] };
        assert_eq!(parse_states(&f), vec![RawState { id: 3, mode: 1, fault: 2, pos: 16, vel: -1, tqe: -32767 }]);
        let f = Frame { cmd: cmd::MOTOR_VERSION, payload: vec![1, 4, 4, 6] };
        assert_eq!(parse_versions(&f)[0].combined(), combine_version(4, 4, 6));
    }
}
