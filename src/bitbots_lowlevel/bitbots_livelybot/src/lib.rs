//! Hardware interface of the livelybot (Pi Plus) robot, ported from the vendor SDK (`livelybot_hardware_sdk` at the
//! tag `ros2-migration-basis`): the motors behind the CAN boards (`robot_node`), the Yesense IMU
//! (`yesense_imu_node`) and the power board on the CAN bus (`power_node`).

pub mod config;
pub mod motor;
pub mod protocol;
pub mod serial;
pub mod yesense;
