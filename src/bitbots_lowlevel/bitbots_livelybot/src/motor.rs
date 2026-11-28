//! Motor models and the unit conversions of the original `motor.cc`.
//!
//! The arithmetic reproduces the C++ expressions exactly, including where they use single precision (`float`
//! operands) and where values are promoted to double precision (double literals), so the encoded integers are
//! identical. This is checked against the original implementation in `tests/golden.rs`.

// The constants are the literals of the original (e.g. its own 2π), not approximations to replace
#![allow(clippy::approx_constant)]

use crate::protocol::{POSITION_UNSET, TxBuffer, cmd};

/// `my_2pi` of the original (single precision)
#[allow(clippy::excessive_precision)]
pub const MY_2PI: f32 = 6.28318530717_f32;

/// Supported motor models (`motor_type`)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorType {
    Null,
    M3536_32,
    M4538_19,
    M5046_20,
    M5047_09,
    M5047_36,
    M4438_30,
    M4438_32,
    M6056_36,
    M5043_20,
    M7256_35,
    M60sg35,
    M60bm35,
    M5047_36_2,
    /// Torque correction is done by the motor firmware (major firmware version 5)
    General,
}

impl MotorType {
    /// Model names of the robot configuration (`motor_type2`)
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "NULL" => Self::Null,
            "3536_32" => Self::M3536_32,
            "4538_19" => Self::M4538_19,
            "5046_20" => Self::M5046_20,
            "5047_9" => Self::M5047_09,
            "5047_36" => Self::M5047_36,
            "4438_30" => Self::M4438_30,
            "4438_32" => Self::M4438_32,
            "6056_36" => Self::M6056_36,
            "5043_20" => Self::M5043_20,
            "7256_35" => Self::M7256_35,
            "60SG_35" => Self::M60sg35,
            "60BM_35" => Self::M60bm35,
            "5047_36_2" => Self::M5047_36_2,
            "General" => Self::General,
            _ => return None,
        })
    }

    /// Torque coefficients `(k, d)`: `torque = raw * k + d`
    fn torque_coefficients(self) -> Option<(f64, f64)> {
        Some(match self {
            Self::Null => return None,
            Self::M3536_32 => (0.004581, -0.105),
            Self::M5046_20 => (0.005280, -0.07),
            Self::M4538_19 => (0.004450, -0.05),
            Self::M5047_36 => (0.004938, -0.03313),
            Self::M5047_09 => (0.005330, -0.034809),
            Self::M4438_30 => (0.005256, -0.05),
            Self::M4438_32 => (0.005584, -0.083),
            Self::M5047_36_2 => (0.008030, -0.35),
            Self::M6056_36 => (0.006770, -0.1),
            Self::M7256_35 => (0.00677, -0.244),
            Self::M60sg35 | Self::M60bm35 => (0.007942, -0.18),
            Self::M5043_20 => (0.009660, -0.115),
            Self::General => (0.005000, 0.0),
        })
    }

    /// Divisor of the controller gains (`pid_scale`)
    fn pid_scale(self) -> Option<f64> {
        Some(match self {
            Self::Null => return None,
            Self::M3536_32 => 0.004581,
            Self::M5046_20 => 0.5330,
            Self::M4538_19 => 0.4938,
            Self::M5047_36 => 0.4938,
            Self::M5047_09 => 0.5470,
            Self::M4438_30 => 0.5256,
            Self::M4438_32 => 0.5584,
            Self::M5047_36_2 => 0.8030,
            Self::M6056_36 => 0.6770,
            Self::M7256_35 => 0.00677,
            Self::M60sg35 | Self::M60bm35 => 0.7942,
            Self::M5043_20 => 0.9660,
            Self::General => 0.5000,
        })
    }
}

/// C++ conversion of a double to `int16_t` as compiled for x86-64/aarch64: truncation to `int32_t`, then the lower
/// 16 bits. Values outside of the `int16_t` range wrap around like in the original.
fn c_i16(value: f64) -> i16 {
    value as i32 as i16
}

/// Position (rad) to the wire format (`pos_float2int`, radian convention)
pub fn pos_to_raw(position: f32) -> i16 {
    c_i16((position / MY_2PI) as f64 * 10000.0)
}

/// Velocity (rad/s) to the wire format (`vel_float2int`)
pub fn vel_to_raw(velocity: f32) -> i16 {
    c_i16((velocity / MY_2PI) as f64 * 4000.0)
}

/// Position from the wire format (`pos_int2float`)
pub fn pos_from_raw(raw: i16) -> f32 {
    ((raw as f32 * MY_2PI) as f64 / 10000.0) as f32
}

/// Velocity from the wire format (`vel_int2float`)
pub fn vel_from_raw(raw: i16) -> f32 {
    ((raw as f32 * MY_2PI) as f64 / 4000.0) as f32
}

/// Torque (Nm) to the wire format (`tqe_float2int`); `None` for the `NULL` type (the original logs an error and
/// sends 0)
pub fn torque_to_raw(torque: f32, motor_type: MotorType) -> Option<i16> {
    motor_type.torque_coefficients().map(|(k, d)| c_i16((torque as f64 - d) / k))
}

/// Torque from the wire format (`tqe_int2float`)
pub fn torque_from_raw(raw: i16, motor_type: MotorType) -> Option<f32> {
    motor_type.torque_coefficients().map(|(k, d)| (raw as f64 * k + d) as f32)
}

/// Saturation of the controller gains (`int16_limit`); returns whether the gain was saturated
fn gain_limit(value: i32) -> (i16, bool) {
    if value >= 32700 {
        (32700, true)
    } else if value <= -32700 {
        (-32700, true)
    } else {
        (value as i16, false)
    }
}

/// Controller gain (kp, ki or kd) to the wire format (`kp_float2int`); also returns whether it saturated
pub fn gain_to_raw(gain: f32, motor_type: MotorType) -> Option<(i16, bool)> {
    let scaled = (gain as f64 / motor_type.pid_scale()?) as f32;
    Some(gain_limit((scaled * 10.0 * MY_2PI) as i32))
}

/// Configuration of one motor (`robot.CANboard.No_<b>_CANboard.CANport.CANport_<p>.motor.motor<n>`)
#[derive(Debug, Clone)]
pub struct MotorConfig {
    pub name: String,
    pub id: u8,
    pub motor_type: MotorType,
    pub pos_limit: Option<(f32, f32)>,
    pub torque_limit: Option<(f32, f32)>,
    pub default_kp: f32,
    pub default_kd: f32,
}

/// Decoded feedback of a motor (`motor_back_t`)
#[derive(Debug, Clone, Copy)]
pub struct Feedback {
    /// Node clock time of the last update in seconds (0: never)
    pub time: f64,
    pub mode: u8,
    pub fault: u8,
    pub position: f32,
    pub velocity: f32,
    pub torque: f32,
}

impl Default for Feedback {
    fn default() -> Self {
        // Like the original, the position is 999 until the first feedback arrived
        Self { time: 0.0, mode: 0, fault: 0, position: 999.0, velocity: 0.0, torque: 0.0 }
    }
}

/// Result of converting a raw state, with the limit violations of the original `fresh_data`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LimitViolation {
    PositionUpper,
    PositionLower,
    TorqueUpper,
    TorqueLower,
}

impl MotorConfig {
    /// Converts raw feedback (`fresh_data`)
    #[allow(clippy::too_many_arguments)]
    pub fn decode(
        &self,
        motor_type: MotorType,
        mode: u8,
        fault: u8,
        pos: i16,
        vel: i16,
        tqe: i16,
        time: f64,
    ) -> (Feedback, Vec<LimitViolation>) {
        let fb = Feedback {
            time,
            mode,
            fault,
            position: pos_from_raw(pos),
            velocity: vel_from_raw(vel),
            torque: torque_from_raw(tqe, motor_type).unwrap_or(0.0),
        };
        let mut violations = Vec::new();
        if let Some((lower, upper)) = self.pos_limit {
            if fb.position > upper {
                violations.push(LimitViolation::PositionUpper);
            } else if fb.position < lower {
                violations.push(LimitViolation::PositionLower);
            }
        }
        if let Some((lower, upper)) = self.torque_limit {
            if fb.torque > upper {
                violations.push(LimitViolation::TorqueUpper);
            } else if fb.torque < lower {
                violations.push(LimitViolation::TorqueLower);
            }
        }
        (fb, violations)
    }
}

/// Size of one entry of a pos/vel/torque/kp/kd command (`motor_pos_val_tqe_rpd_s`)
const ENTRY_5PARAM: usize = 10;

/// Writes the command of one motor into the port buffer in mode `0xB0` (`pos_vel_tqe_kp_kd2`).
///
/// `id_max` is the largest motor id of the port; the payload holds one entry per id up to it. When the buffer
/// switches to this command, every entry is reset to "unset" (position [`POSITION_UNSET`], everything else 0).
/// Returns whether a gain saturated.
#[allow(clippy::too_many_arguments)]
pub fn write_pos_vel_tqe_kp_kd2(
    tx: &mut TxBuffer,
    id_max: u8,
    id: u8,
    motor_type: MotorType,
    position: f32,
    velocity: f32,
    torque: f32,
    kp: f32,
    kd: f32,
) -> bool {
    tx.ensure(cmd::POS_VEL_TQE_KP_KD2, id_max as usize * ENTRY_5PARAM, |data| {
        for i in 0..id_max as usize {
            let entry = &mut data[i * ENTRY_5PARAM..(i + 1) * ENTRY_5PARAM];
            entry.fill(0);
            entry[..2].copy_from_slice(&POSITION_UNSET.to_le_bytes());
        }
    });
    let (kp, kp_sat) = gain_to_raw(kp, motor_type).unwrap_or((0, false));
    let (kd, kd_sat) = gain_to_raw(kd, motor_type).unwrap_or((0, false));
    let offset = (id as usize - 1) * ENTRY_5PARAM;
    tx.set_i16(offset, pos_to_raw(position));
    tx.set_i16(offset + 2, vel_to_raw(velocity));
    tx.set_i16(offset + 4, torque_to_raw(torque, motor_type).unwrap_or(0));
    tx.set_i16(offset + 6, kp);
    tx.set_i16(offset + 8, kd);
    kp_sat || kd_sat
}

/// Writes a velocity command of one motor (`velocity`, used to poll the state with the oldest firmware)
pub fn write_velocity(tx: &mut TxBuffer, id_max: u8, id: u8, velocity: f32) {
    tx.ensure(cmd::VELOCITY, id_max as usize * 2, |data| data[..id_max as usize * 2].fill(0));
    tx.set_i16((id as usize - 1) * 2, vel_to_raw(velocity));
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The checks of the original `test_motor_conversion.cpp`
    #[test]
    fn conversions_round_trip() {
        let p = pos_to_raw(1.5708);
        assert!((pos_from_raw(p) - 1.5708).abs() < 1e-3);
        let n = pos_to_raw(-1.5708);
        assert!(n < 0 && (pos_from_raw(n) + 1.5708).abs() < 1e-3);
        assert!((vel_from_raw(vel_to_raw(3.14159)) - 3.14159).abs() < 5e-3);
        assert_eq!((pos_to_raw(0.0), vel_to_raw(0.0)), (0, 0));
        assert_eq!(pos_to_raw(MY_2PI), 10000);
    }

    #[test]
    fn command_frame_layout() {
        let mut tx = TxBuffer::default();
        write_pos_vel_tqe_kp_kd2(&mut tx, 3, 2, MotorType::M5047_36_2, 0.0, 0.0, 0.0, 100.0, 1.0);
        let p = tx.payload();
        assert_eq!(p.len(), 30);
        assert_eq!(i16::from_le_bytes([p[0], p[1]]), POSITION_UNSET, "motor 1 is not commanded");
        assert_eq!(i16::from_le_bytes([p[10], p[11]]), 0);
        // torque 0 Nm is +0.35 / 0.00803 = 43.58 raw (truncated)
        assert_eq!(i16::from_le_bytes([p[14], p[15]]), 43);
        assert_eq!(i16::from_le_bytes([p[20], p[21]]), POSITION_UNSET, "motor 3 is not commanded");
    }

    #[test]
    fn gains_saturate() {
        assert_eq!(gain_to_raw(1e6, MotorType::M4438_30), Some((32700, true)));
        assert_eq!(gain_to_raw(0.0, MotorType::Null), None);
    }
}
