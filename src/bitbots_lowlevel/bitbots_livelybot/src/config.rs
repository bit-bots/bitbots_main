//! Robot description of the motor hardware (`config/robot.yaml`, unchanged from the vendor SDK).
//!
//! The file describes CAN boards, their ports and the motors on each port with numbered keys
//! (`No_<b>_CANboard`, `CANport_<p>`, `motor<n>`), so it is read as a hardware description instead of declared
//! parameters. The ROS 2 wrapper (`/**: ros__parameters:`) is optional.

use std::path::Path;

use anyhow::{Context as _, Result, anyhow, bail};
use serde_yaml_ng::Value;

use crate::motor::{MotorConfig, MotorType};

/// Motors per CAN port supported by the boards (`PORT_MOTOR_NUM_MAX`)
pub const PORT_MOTOR_NUM_MAX: usize = 30;

#[derive(Debug, Clone)]
pub struct PortConfig {
    /// 1 based index into the sorted list of detected CAN board serial ports
    pub serial_id: usize,
    pub motors: Vec<MotorConfig>,
}

impl PortConfig {
    /// Largest motor id of the port (the payload of multi motor commands has one entry per id up to it)
    pub fn id_max(&self) -> u8 {
        self.motors.iter().map(|m| m.id).max().unwrap_or(0)
    }
}

#[derive(Debug, Clone)]
pub struct BoardConfig {
    pub ports: Vec<PortConfig>,
}

#[derive(Debug, Clone)]
pub struct RobotConfig {
    pub robot_name: String,
    /// Prefix of the serial devices of the CAN boards (e.g. `/dev/ttyACM`)
    pub serial_type: String,
    pub baudrate: u32,
    /// Control mode of the state polling of the oldest firmware (the joint commands always use mode 12)
    pub control_type: i64,
    pub boards: Vec<BoardConfig>,
}

impl RobotConfig {
    pub fn motors(&self) -> impl Iterator<Item = &MotorConfig> {
        self.boards.iter().flat_map(|b| b.ports.iter()).flat_map(|p| p.motors.iter())
    }

    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("Cannot read {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("Invalid robot description {}", path.display()))
    }

    pub fn parse(text: &str) -> Result<Self> {
        let root: Value = serde_yaml_ng::from_str(text)?;
        let robot = root
            .get("/**")
            .and_then(|v| v.get("ros__parameters"))
            .unwrap_or(&root)
            .get("robot")
            .ok_or_else(|| anyhow!("missing `robot`"))?;
        let int = |v: &Value, key: &str| v.get(key).and_then(Value::as_i64).ok_or_else(|| anyhow!("missing `{key}`"));
        let float = |v: &Value, key: &str| v.get(key).and_then(Value::as_f64).ok_or_else(|| anyhow!("missing `{key}`"));
        let string = |v: &Value, key: &str| {
            v.get(key).and_then(Value::as_str).map(str::to_string).ok_or_else(|| anyhow!("missing `{key}`"))
        };
        let boolean = |v: &Value, key: &str| v.get(key).and_then(Value::as_bool).unwrap_or(false);

        let board_num = int(robot, "CANboard_num")?;
        let mut boards = Vec::new();
        for b in 1..=board_num {
            let board = robot
                .get("CANboard")
                .and_then(|v| v.get(format!("No_{b}_CANboard")))
                .ok_or_else(|| anyhow!("missing CANboard No_{b}_CANboard"))?;
            let port_num = int(board, "CANport_num")?;
            let mut ports = Vec::new();
            for p in 1..=port_num {
                let ctx = format!("CANboard {b} CANport {p}");
                let port = board
                    .get("CANport")
                    .and_then(|v| v.get(format!("CANport_{p}")))
                    .ok_or_else(|| anyhow!("missing {ctx}"))?;
                let serial_id = int(port, "serial_id").with_context(|| ctx.clone())?;
                let motor_num = int(port, "motor_num").with_context(|| ctx.clone())? as usize;
                if motor_num > PORT_MOTOR_NUM_MAX {
                    bail!("{ctx}: {motor_num} motors configured, the boards support up to {PORT_MOTOR_NUM_MAX}");
                }
                let mut motors = Vec::new();
                for m in 1..=motor_num {
                    let mctx = format!("{ctx} motor{m}");
                    let motor = port
                        .get("motor")
                        .and_then(|v| v.get(format!("motor{m}")))
                        .ok_or_else(|| anyhow!("missing {mctx}"))?;
                    let type_name = string(motor, "type").with_context(|| mctx.clone())?;
                    let motor_type = MotorType::from_name(&type_name)
                        .ok_or_else(|| anyhow!("{mctx}: unknown motor model {type_name}"))?;
                    let id = int(motor, "id").with_context(|| mctx.clone())?;
                    if !(1..=255).contains(&id) {
                        bail!("{mctx}: invalid id {id}");
                    }
                    let limit = |enable: &str, lower: &str, upper: &str| -> Result<Option<(f32, f32)>> {
                        Ok(if boolean(motor, enable) {
                            Some((float(motor, lower)? as f32, float(motor, upper)? as f32))
                        } else {
                            None
                        })
                    };
                    let defaults = motor.get("controller_defaults");
                    // The original falls back to 0.01 if the controller defaults are missing
                    let gain =
                        |key: &str| defaults.and_then(|d| d.get(key)).and_then(Value::as_f64).unwrap_or(0.01) as f32;
                    motors.push(MotorConfig {
                        name: string(motor, "name").with_context(|| mctx.clone())?,
                        id: id as u8,
                        motor_type,
                        pos_limit: limit("pos_limit_enable", "pos_lower", "pos_upper").with_context(|| mctx.clone())?,
                        torque_limit: limit("tor_limit_enable", "tor_lower", "tor_upper")
                            .with_context(|| mctx.clone())?,
                        default_kp: gain("kp"),
                        default_kd: gain("kd"),
                    });
                }
                ports.push(PortConfig { serial_id: serial_id as usize, motors });
            }
            boards.push(BoardConfig { ports });
        }
        let mut names: Vec<&str> =
            boards.iter().flat_map(|b| &b.ports).flat_map(|p| &p.motors).map(|m| m.name.as_str()).collect();
        names.sort_unstable();
        if let Some(w) = names.windows(2).find(|w| w[0] == w[1]) {
            bail!("joint {} is configured twice", w[0]);
        }
        Ok(Self {
            robot_name: string(robot, "robot_name").unwrap_or_default(),
            serial_type: string(robot, "Serial_Type")?,
            baudrate: int(robot, "serial_baudrate")? as u32,
            control_type: int(robot, "control_type")?,
            boards,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn robot_description_of_the_pi_plus() {
        let config = RobotConfig::parse(include_str!("../config/robot.yaml")).unwrap();
        assert_eq!(config.boards.len(), 1);
        assert_eq!(config.boards[0].ports.len(), 5);
        assert_eq!(config.motors().count(), 22);
        assert_eq!(config.serial_type, "/dev/ttyACM");
        assert_eq!(config.control_type, 12);
        let first = &config.boards[0].ports[0].motors[0];
        assert_eq!((first.name.as_str(), first.id, first.motor_type), ("l_ankle_roll_joint", 1, MotorType::M5047_36_2));
        assert!(first.pos_limit.is_none());
        assert_eq!((first.default_kp, first.default_kd), (100.0, 1.0));
        let head = &config.boards[0].ports[4];
        assert_eq!(head.id_max(), 2);
        assert_eq!(head.motors[1].name, "head_pitch_joint");
    }
}
