//! Battery management system and power switch board on the CAN bus `can0` (port of `livelybot_power/power_node`).
//!
//! Publishes `battery_voltage`, `battery_current`, `battery_temperature` (`std_msgs.Float32`), `bms_error`
//! (`std_msgs.Int8`), `power_switch_state` (`livelybot_msg.PowerSwitch`) and `power_detect_state`
//! (`livelybot_msg.PowerDetect`); forwards `power_switch_control` (`livelybot_msg.PowerSwitch`) to the power board.

use std::{io, os::fd::RawFd, sync::Arc};

use anyhow::{Context as _, Result, bail};
use bitbots_core::{
    Params, Publisher, Qos,
    msgs::{livelybot_msg, std_msgs},
};

const BMS_ADDR: u8 = 0x06;
const POWER_SWITCH_ADDR: u8 = 0x07;
const ORANGEPI_ADDR: u32 = 0x01;

#[derive(Params, Clone, Debug)]
struct Config {
    /// CAN interface of the power board
    #[param(default = "can0", read_only)]
    can_device: String,
}

/// Raw CAN socket (classic frames)
struct CanSocket(RawFd);

impl CanSocket {
    fn open(interface: &str) -> Result<Self> {
        // SAFETY: socket, ioctl and bind with correctly sized and initialized structures
        unsafe {
            let fd = libc::socket(libc::PF_CAN, libc::SOCK_RAW, libc::CAN_RAW);
            if fd < 0 {
                return Err(io::Error::last_os_error()).context("Error creating the CAN socket");
            }
            let socket = Self(fd);
            let mut ifr: libc::ifreq = std::mem::zeroed();
            if interface.len() >= ifr.ifr_name.len() {
                bail!("CAN interface name {interface} is too long");
            }
            for (dst, src) in ifr.ifr_name.iter_mut().zip(interface.bytes()) {
                *dst = src as libc::c_char;
            }
            if libc::ioctl(fd, libc::SIOCGIFINDEX, &mut ifr) < 0 {
                return Err(io::Error::last_os_error()).with_context(|| format!("CAN interface {interface} not found"));
            }
            let mut addr: libc::sockaddr_can = std::mem::zeroed();
            addr.can_family = libc::AF_CAN as libc::sa_family_t;
            addr.can_ifindex = ifr.ifr_ifru.ifru_ifindex;
            let len = std::mem::size_of::<libc::sockaddr_can>() as libc::socklen_t;
            if libc::bind(fd, &addr as *const libc::sockaddr_can as *const libc::sockaddr, len) < 0 {
                return Err(io::Error::last_os_error()).with_context(|| format!("Error binding to {interface}"));
            }
            Ok(socket)
        }
    }

    fn read(&self) -> io::Result<libc::can_frame> {
        // SAFETY: reads at most one can_frame into a zeroed structure
        unsafe {
            let mut frame: libc::can_frame = std::mem::zeroed();
            let n = libc::read(
                self.0,
                &mut frame as *mut libc::can_frame as *mut libc::c_void,
                std::mem::size_of::<libc::can_frame>(),
            );
            if n < 0 { Err(io::Error::last_os_error()) } else { Ok(frame) }
        }
    }

    fn send(&self, can_id: u32, data: &[u8]) -> io::Result<()> {
        // SAFETY: writes one fully initialized can_frame
        unsafe {
            let mut frame: libc::can_frame = std::mem::zeroed();
            frame.can_id = can_id;
            frame.can_dlc = data.len().min(8) as u8;
            frame.data[..data.len().min(8)].copy_from_slice(&data[..data.len().min(8)]);
            let n = libc::write(
                self.0,
                &frame as *const libc::can_frame as *const libc::c_void,
                std::mem::size_of::<libc::can_frame>(),
            );
            if n < 0 { Err(io::Error::last_os_error()) } else { Ok(()) }
        }
    }
}

impl Drop for CanSocket {
    fn drop(&mut self) {
        // SAFETY: closes the socket owned by this struct
        unsafe { libc::close(self.0) };
    }
}

struct Publishers {
    voltage: Publisher<std_msgs::Float32>,
    current: Publisher<std_msgs::Float32>,
    temperature: Publisher<std_msgs::Float32>,
    bms_error: Publisher<std_msgs::Int8>,
    switch_state: Publisher<livelybot_msg::PowerSwitch>,
    detect_state: Publisher<livelybot_msg::PowerDetect>,
}

/// Decoded content of a frame of the power boards (`can_recv_parse`)
#[derive(Debug, PartialEq)]
enum PowerFrame {
    Battery { voltage: f32, current: f32, temperature: f32 },
    BmsError(i8),
    Detect { voltage: f32, current: f32 },
    Switch { control_switch: u8, power_switch: u8 },
}

fn parse(can_id: u32, data: &[u8; 8]) -> Option<PowerFrame> {
    let dev_addr = (can_id >> 7) as u8;
    let data_type = ((can_id >> 1) & 0x3F) as u8;
    // Frames with the append flag (and, like in the original, any flag above bit 10) are ignored
    if can_id >> 10 != 0 {
        return None;
    }
    let value = |i: usize| i16::from_le_bytes([data[i], data[i + 1]]) as f32 / 100.0;
    match (dev_addr, data_type) {
        (BMS_ADDR, 0x01) => Some(PowerFrame::Battery { voltage: value(0), current: value(2), temperature: value(4) }),
        (BMS_ADDR, 0x02) => Some(PowerFrame::BmsError(data[0] as i8)),
        (POWER_SWITCH_ADDR, 0x01) => Some(PowerFrame::Detect { voltage: value(0), current: value(2) }),
        (POWER_SWITCH_ADDR, 0x02) => Some(PowerFrame::Switch { control_switch: data[0], power_switch: data[1] }),
        _ => None,
    }
}

fn publish(p: &Publishers, frame: PowerFrame) -> Result<()> {
    match frame {
        PowerFrame::Battery { voltage, current, temperature } => {
            p.voltage.publish(&std_msgs::Float32 { data: voltage })?;
            p.current.publish(&std_msgs::Float32 { data: current })?;
            p.temperature.publish(&std_msgs::Float32 { data: temperature })?;
        }
        PowerFrame::BmsError(code) => p.bms_error.publish(&std_msgs::Int8 { data: code as i32 })?,
        PowerFrame::Detect { voltage, current } => {
            p.detect_state.publish(&livelybot_msg::PowerDetect { voltage, current, power: voltage * current })?
        }
        PowerFrame::Switch { control_switch, power_switch } => p.switch_state.publish(&livelybot_msg::PowerSwitch {
            control_switch: control_switch as u32,
            power_switch: power_switch as u32,
        })?,
    }
    Ok(())
}

fn main() -> Result<()> {
    bitbots_core::run("power_node", |node| async move {
        let config = node.params::<Config>()?.get();
        let latest = || Qos::default().depth(1);
        let publishers = Arc::new(Publishers {
            voltage: node.publisher("battery_voltage", latest()).await?,
            current: node.publisher("battery_current", latest()).await?,
            temperature: node.publisher("battery_temperature", latest()).await?,
            bms_error: node.publisher("bms_error", latest()).await?,
            switch_state: node.publisher("power_switch_state", latest()).await?,
            detect_state: node.publisher("power_detect_state", latest()).await?,
        });
        let commands = node.subscriber::<livelybot_msg::PowerSwitch>("power_switch_control", latest()).await?;
        // The CAN interface may be down (e.g. not configured yet). Unlike the original, whose receive thread ended
        // silently on the first error, the node keeps retrying, so the power board is used as soon as it is available.
        let mut last_error: Option<String> = None;
        loop {
            let result = async {
                let socket = Arc::new(CanSocket::open(&config.can_device)?);
                let reader_socket = socket.clone();
                let reader_publishers = publishers.clone();
                let mut reader = tokio::task::spawn_blocking(move || -> Result<()> {
                    loop {
                        let frame = reader_socket.read().context("Error receiving CAN frame")?;
                        if let Some(f) = parse(frame.can_id, &frame.data) {
                            publish(&reader_publishers, f)?;
                        }
                    }
                });
                tracing::info!("Power node started, listening on {}", config.can_device);
                loop {
                    tokio::select! {
                        msg = commands.recv() => {
                            let can_id = (ORANGEPI_ADDR << 7) | (1 << 1);
                            if let Err(e) = socket.send(can_id, &[msg.control_switch as u8, msg.power_switch as u8]) {
                                tracing::error!("Error sending CAN frame: {e}");
                            }
                        }
                        result = &mut reader => return result?,
                    }
                }
            }
            .await;
            if let Err(e) = result {
                let message = format!("{e:#}");
                if last_error.as_ref() != Some(&message) {
                    tracing::warn!("{message} (retrying every second, is {} up?)", config.can_device);
                    last_error = Some(message);
                }
                node.clock().sleep(std::time::Duration::from_secs(1)).await;
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_of_the_power_boards() {
        let id = |addr: u32, data_type: u32| (addr << 7) | (data_type << 1);
        let mut data = [0u8; 8];
        data[..6].copy_from_slice(&[0x10, 0x0E, 0xF6, 0xFF, 0x0A, 0x0A]); // 36.00 V, -0.10 A, 25.70 °C
        assert_eq!(
            parse(id(6, 1), &data),
            Some(PowerFrame::Battery { voltage: 36.0, current: -0.1, temperature: 25.7 })
        );
        assert_eq!(
            parse(id(7, 2), &[1, 0, 0, 0, 0, 0, 0, 0]),
            Some(PowerFrame::Switch { control_switch: 1, power_switch: 0 })
        );
        assert_eq!(parse(id(6, 1) | (1 << 10), &data), None, "append flag");
        assert_eq!(parse(id(5, 1), &data), None);
    }
}
