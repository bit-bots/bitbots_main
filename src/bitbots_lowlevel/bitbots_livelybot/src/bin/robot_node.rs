//! Motor interface of the livelybot robot (port of `livelybot_serial/robot_node`).
//!
//! - Finds the serial ports of the CAN boards (USB ids), opens the ports of `robot.yaml` and reads the feedback of
//!   every port in its own thread.
//! - Startup: configures the motor count of every port, detects the board and motor firmware and selects the protocol
//!   version (like the original).
//! - `joint_command` (`bitbots_msgs.JointCommand`): position control (mode 12, `pos_vel_tqe_kp_kd2`) with the gains of
//!   the message or the defaults of the robot description.
//! - `set_torque_individual` (`bitbots_msgs.JointTorque`): torque off holds the current position with (almost) zero
//!   gains, so the joint can be moved by hand; torque on holds the current position with the default gains.
//! - Every 10 ms the motor states are requested and `joint_states` is published with the latest feedback (one cycle
//!   old, like the original). Motors that never answered report the position 999.
//! - `/diagnostics` once per second (`robot_node: DS <joint>`): stale feedback, fault codes, sustained torque overload.
//! - Serial errors (e.g. a USB disconnect): all ports are closed and reopened once the devices are back.
//! - On shutdown all motors are stopped.
//!
//! All commands are handled sequentially in one task, like the single threaded executor of the original.

use std::{
    collections::{HashMap, HashSet},
    fs::File,
    io::{Read, Write},
    path::PathBuf,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
    thread::JoinHandle,
    time::Duration,
};

use anyhow::{Context as _, Result, bail};
use bitbots_core::{
    Clock, Node, Params, Publisher, Qos,
    msgs::{bitbots_msgs, diagnostic_msgs, livelybot_msg, sensor_msgs},
};
use bitbots_livelybot::{
    config::{PortConfig, RobotConfig},
    motor::{self, Feedback, MotorConfig, MotorType},
    protocol::{self, Frame, FrameParser, FunVersion, MotorVersion, TxBuffer, cmd},
    serial,
};
use parking_lot::Mutex;

#[derive(Params, Clone, Debug)]
struct Config {
    /// Robot description with the CAN boards, ports and motors (empty: config/robot.yaml of this package)
    #[param(default = "", read_only)]
    robot_description: String,
    /// Serial devices of the CAN board ports in the order of their `serial_id` instead of the detection by USB id
    /// (for tests with an emulated board; empty on the robot)
    #[param(default = [], read_only)]
    serial_devices: Vec<String>,
    diagnostics: DiagnosticsConfig,
}

#[derive(Params, Clone, Debug)]
struct DiagnosticsConfig {
    /// Feedback older than this (s) is reported as stale
    #[param(default = 0.5, min = 0.0)]
    connection_timeout: f64,
    /// Absolute torque (Nm) that counts as overload
    #[param(default = 10.0, min = 0.0)]
    torque_overload_threshold: f64,
    /// Duration (s) of an overload until it is reported
    #[param(default = 3.0, min = 0.0)]
    torque_overload_duration: f64,
}

/// USB ids of the CAN boards: vendor id → serial ports per board
fn board_port_count(vid: u16, pid: u16) -> Option<u8> {
    match (vid, pid) {
        (0xCAF1, 0xFFFF) => Some(4),
        (0xCAE1, 0xFFFF) => Some(7),
        _ => None,
    }
}

/// A motor with its latest feedback (written by the reader thread of its port)
struct Motor {
    config: MotorConfig,
    board: usize,
    port: usize,
    motor_type: Mutex<MotorType>,
    feedback: Mutex<Feedback>,
    version: Mutex<MotorVersion>,
    state_pub: Publisher<livelybot_msg::MotorState>,
}

/// State of a port updated by the replies of the board
#[derive(Default)]
struct PortState {
    version: f32,
    fun_v: FunVersion,
    mode_flag: u8,
    acked_ids: HashSet<u8>,
}

struct Port {
    board: usize,
    index: usize,
    device: String,
    config: PortConfig,
    writer: File,
    tx: TxBuffer,
    state: Arc<Mutex<PortState>>,
    motors: Vec<Arc<Motor>>,
    running: Arc<AtomicBool>,
    error: Arc<AtomicBool>,
    reader: Option<JoinHandle<()>>,
}

impl Port {
    fn send(&mut self) {
        if self.error.load(Ordering::Relaxed) {
            return;
        }
        if let Err(e) = self.writer.write_all(&self.tx.encode()) {
            tracing::error!("Sending to {} failed: {e}", self.device);
            self.error.store(true, Ordering::Relaxed);
        }
    }

    fn id_max(&self) -> u8 {
        self.config.id_max()
    }

    fn close(&mut self) {
        self.running.store(false, Ordering::Relaxed);
        if let Some(r) = self.reader.take() {
            let _ = r.join();
        }
    }
}

/// Throttles repeated log messages (per key, wall time of the node clock)
struct Throttle(Mutex<HashMap<String, f64>>);

impl Throttle {
    fn ready(&self, key: &str, now: f64, period: f64) -> bool {
        let mut last = self.0.lock();
        match last.get(key) {
            Some(t) if now - t < period => false,
            _ => {
                last.insert(key.to_string(), now);
                true
            }
        }
    }
}

/// What the reader thread of a port shares with the node
struct ReaderShared {
    device: String,
    motors: Vec<Arc<Motor>>,
    state: Arc<Mutex<PortState>>,
    running: Arc<AtomicBool>,
    error: Arc<AtomicBool>,
    clock: Clock,
    throttle: Arc<Throttle>,
}

/// Reader thread of one port (`recv_1for6_42`): parses the replies and updates the motors and the port state
fn spawn_reader(mut file: File, shared: ReaderShared) -> JoinHandle<()> {
    let ReaderShared { device, motors, state, running, error, clock, throttle } = shared;
    std::thread::Builder::new()
        .name(format!("serial {}", device.rsplit('/').next().unwrap_or("")))
        .spawn(move || {
            let by_id: HashMap<u8, Arc<Motor>> = motors.iter().map(|m| (m.config.id, m.clone())).collect();
            let mut parser = FrameParser::default();
            let mut buf = [0u8; 4096];
            while running.load(Ordering::Relaxed) {
                let n = match file.read(&mut buf) {
                    Ok(0) => continue, // timeout without data
                    Ok(n) => n,
                    Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                    Err(e) => {
                        if running.load(Ordering::Relaxed) {
                            tracing::error!("Receiving from {device} failed: {e}");
                            error.store(true, Ordering::Relaxed);
                        }
                        break;
                    }
                };
                parser.push(&buf[..n], |frame| handle_frame(&frame, &by_id, &state, &clock, &throttle));
            }
        })
        .expect("spawning the serial reader thread")
}

fn handle_frame(
    frame: &Frame,
    motors: &HashMap<u8, Arc<Motor>>,
    state: &Mutex<PortState>,
    clock: &Clock,
    throttle: &Throttle,
) {
    match frame.cmd {
        cmd::RESET_ZERO | cmd::CONF_WRITE | cmd::CONF_LOAD => {
            let mut s = state.lock();
            s.mode_flag = frame.cmd;
            s.acked_ids.extend(frame.payload.iter().copied());
        }
        cmd::SET_NUM if frame.payload.len() >= 4 => {
            state.lock().version = frame.payload[2] as f32 + frame.payload[3] as f32 * 0.1;
        }
        cmd::FUN_V if !frame.payload.is_empty() => state.lock().fun_v = frame.payload[0],
        cmd::MOTOR_VERSION => {
            for v in protocol::parse_versions(frame) {
                if let Some(m) = motors.get(&v.id) {
                    *m.version.lock() = v;
                }
            }
        }
        cmd::MOTOR_STATE | cmd::MOTOR_STATE2 => {
            let now = clock.now().as_secs_f64();
            for s in protocol::parse_states(frame) {
                let Some(m) = motors.get(&s.id) else { continue };
                let motor_type = *m.motor_type.lock();
                let (fb, violations) = m.config.decode(motor_type, s.mode, s.fault, s.pos, s.vel, s.tqe, now);
                *m.feedback.lock() = fb;
                for v in violations {
                    // The original only logs the limit violations
                    let key = format!("{}{v:?}", m.config.name);
                    if throttle.ready(&key, now, 1.0) {
                        tracing::error!("Motor {} ({}) exceeded its {v:?} limit", m.config.id, m.config.name);
                    }
                }
                if m.state_pub.has_subscribers() {
                    let _ = m.state_pub.publish(&livelybot_msg::MotorState {
                        pos: fb.position,
                        vel: fb.velocity,
                        tau: fb.torque,
                        temperature: 0,
                    });
                }
            }
        }
        _ => {}
    }
}

struct Robot {
    node: Node,
    config: RobotConfig,
    serial_devices: Vec<String>,
    ports: Vec<Port>,
    motors: Vec<Arc<Motor>>,
    fun_v: FunVersion,
    slave_v: f32,
    torque_off: HashSet<String>,
    throttle: Arc<Throttle>,
}

impl Robot {
    async fn sleep_ms(&self, ms: u64) {
        self.node.clock().sleep(Duration::from_millis(ms)).await;
    }

    /// Detects the serial ports of the CAN boards and opens the configured ones (`init_ser`)
    async fn open_ports(&mut self) -> Result<()> {
        if !self.serial_devices.is_empty() {
            tracing::warn!(
                "Using the configured serial devices {:?} instead of the detected boards",
                self.serial_devices
            );
            let found = self.serial_devices.clone();
            return self.open_found(found).await;
        }
        let mut found = Vec::new();
        let mut ports_per_board: Option<u8> = None;
        for device in serial::list_ports(&self.config.serial_type) {
            if let Some(n) = serial::usb_vid_pid(&device).and_then(|(vid, pid)| board_port_count(vid, pid)) {
                tracing::info!("Serial port {} = {device}", found.len());
                found.push(device);
                ports_per_board = Some(ports_per_board.map_or(n, |p| p.min(n)));
            }
        }
        let Some(ports_per_board) = ports_per_board else { bail!("No communication board detected") };
        let expected = ports_per_board as usize * self.config.boards.len();
        if found.len() < expected {
            bail!("Fewer communication board serial ports detected ({}) than expected ({expected})", found.len());
        }
        self.open_found(found).await
    }

    /// Opens the configured ports of the found serial devices and starts their readers
    async fn open_found(&mut self, found: Vec<String>) -> Result<()> {
        let mut publishers: HashMap<String, Publisher<livelybot_msg::MotorState>> = HashMap::new();
        for m in self.config.motors() {
            let topic = format!("/livelybot_real_real/{}_controller/state", m.name);
            publishers.insert(m.name.clone(), self.node.publisher(&topic, Qos::sensor()).await?);
        }
        self.ports.clear();
        self.motors.clear();
        for (b, board) in self.config.boards.iter().enumerate() {
            let mut used = HashSet::new();
            for (p, port_config) in board.ports.iter().enumerate() {
                let id = port_config.serial_id;
                if id < 1 || id > found.len() {
                    bail!("serial_id {id} of CANboard {} CANport {} is out of range", b + 1, p + 1);
                }
                if !used.insert(id) {
                    bail!("Duplicate serial_id {id}");
                }
                let device = found[id - 1].clone();
                let writer = serial::open_raw(&device, self.config.baudrate)?;
                let reader_file = writer.try_clone()?;
                let motors: Vec<Arc<Motor>> = port_config
                    .motors
                    .iter()
                    .map(|m| {
                        Arc::new(Motor {
                            config: m.clone(),
                            board: b + 1,
                            port: p + 1,
                            motor_type: Mutex::new(m.motor_type),
                            feedback: Mutex::new(Feedback::default()),
                            version: Mutex::new(MotorVersion::default()),
                            state_pub: publishers[&m.name].clone(),
                        })
                    })
                    .collect();
                let state = Arc::new(Mutex::new(PortState { fun_v: protocol::FUN_V1, ..Default::default() }));
                let running = Arc::new(AtomicBool::new(true));
                let error = Arc::new(AtomicBool::new(false));
                let reader = spawn_reader(
                    reader_file,
                    ReaderShared {
                        device: device.clone(),
                        motors: motors.clone(),
                        state: state.clone(),
                        running: running.clone(),
                        error: error.clone(),
                        clock: self.node.clock().clone(),
                        throttle: self.throttle.clone(),
                    },
                );
                self.motors.extend(motors.iter().cloned());
                self.ports.push(Port {
                    board: b + 1,
                    index: p + 1,
                    device,
                    config: port_config.clone(),
                    writer,
                    tx: TxBuffer::default(),
                    state,
                    motors,
                    running,
                    error,
                    reader: Some(reader),
                });
            }
        }
        Ok(())
    }

    /// Configures the motor count of every port and reads the board firmware version (`set_port_motor_num`)
    async fn set_port_motor_num(&mut self) {
        for i in 0..self.ports.len() {
            let motor_num = self.ports[i].config.motors.len() as u8;
            self.ports[i].tx.single(cmd::SET_NUM, motor_num);
            let mut connected = false;
            for _ in 0..1000 {
                self.ports[i].send();
                self.sleep_ms(20).await;
                if self.ports[i].state.lock().version >= 2.0 {
                    connected = true;
                    break;
                }
            }
            let port = &self.ports[i];
            let version = port.state.lock().version;
            if connected {
                tracing::info!("CANboard({}) version is: v{version:.1}", port.board);
            } else {
                tracing::error!("CANboard({}) CANport({}) connection disconnected!", port.board, port.index);
            }
            self.slave_v = version;
        }
    }

    /// Requests the motor states (`send_get_motor_state_cmd`)
    fn request_states(&mut self) {
        if self.fun_v >= protocol::FUN_V4 {
            for p in &mut self.ports {
                p.tx.single(cmd::MOTOR_STATE2, 0x7f);
                p.send();
            }
        } else if self.fun_v >= protocol::FUN_V2 || self.config.control_type == 0 {
            for p in &mut self.ports {
                p.tx.single(cmd::MOTOR_STATE, 0x7f);
                p.send();
            }
        } else {
            // The oldest firmware answers velocity commands with the state
            for p in &mut self.ports {
                let id_max = p.id_max();
                for m in &p.motors {
                    motor::write_velocity(&mut p.tx, id_max, m.config.id, 0.0);
                }
            }
            self.send_all();
        }
    }

    /// Sends the buffers of all ports (`motor_send_2`)
    fn send_all(&mut self) {
        for p in &mut self.ports {
            p.send();
        }
    }

    fn first_ports_of_boards(&self) -> Vec<usize> {
        let mut seen = HashSet::new();
        (0..self.ports.len()).filter(|&i| seen.insert(self.ports[i].board)).collect()
    }

    async fn fdcan_reset(&mut self) {
        tracing::info!("CAN board FDCAN reset.");
        for i in self.first_ports_of_boards() {
            self.ports[i].tx.single(cmd::FDCAN_RESET, 0);
            for _ in 0..3 {
                self.ports[i].send();
            }
        }
        self.sleep_ms(10).await;
    }

    fn log_disconnected(&self, connected: impl Fn(&Motor) -> bool) -> bool {
        let missing: Vec<&Arc<Motor>> = self.motors.iter().filter(|m| !connected(m)).collect();
        for m in &missing {
            tracing::error!(
                "CANboard({}) CANport({}) id({}) — motor {} disconnected!",
                m.board,
                m.port,
                m.config.id,
                m.config.name
            );
        }
        if missing.is_empty() {
            tracing::info!("All motor connections are normal.");
        }
        missing.is_empty()
    }

    /// Waits for the state of all motors (oldest firmware, `chevk_motor_connection_position`)
    async fn check_connection_position(&mut self) {
        let connected = |m: &Motor| m.feedback.lock().position != 999.0;
        tracing::info!("Detecting motor connections...");
        for t in 1..=2000 {
            self.request_states();
            self.sleep_ms(1).await;
            if self.motors.iter().all(|m| connected(m)) {
                break;
            }
            if t % 1000 == 0 {
                tracing::info!("Waiting for motor state...");
            }
        }
        if !self.log_disconnected(connected) {
            self.sleep_ms(3000).await;
        }
    }

    /// Waits for the firmware versions of all motors and selects the protocol (`chevk_motor_connection_version`)
    async fn check_connection_version(&mut self) -> Result<()> {
        if self.slave_v < 4.0 {
            bail!("The current communication board does not support the motor version query");
        }
        let connected = |m: &Motor| m.version.lock().major != 0;
        tracing::info!("Detecting motor connections...");
        for t in 1..=20 {
            for p in &mut self.ports {
                p.tx.single(cmd::MOTOR_VERSION, 0x7f);
                p.send();
            }
            self.sleep_ms(100).await;
            if self.motors.iter().all(|m| connected(m)) {
                break;
            }
            if t % 10 == 0 {
                tracing::info!("Waiting for motor connection...");
            }
        }
        if !self.log_disconnected(connected) {
            self.sleep_ms(3000).await;
        }
        self.detect_motor_versions().await
    }

    /// Selects the protocol version from the oldest motor firmware (`motor_version_detection`)
    async fn detect_motor_versions(&mut self) -> Result<()> {
        tracing::info!("--------------- Motor versions ---------------");
        let mut oldest = 0xFFFFu16;
        for (i, m) in self.motors.iter().enumerate() {
            let v = *m.version.lock();
            tracing::info!("motors[{i:02}]: id:{:02} v{}.{}.{} ({})", v.id, v.major, v.minor, v.patch, m.config.name);
            let combined = v.combined();
            if combined != 0 && combined < oldest {
                oldest = combined;
            }
        }
        tracing::info!("----------------------------------------------");
        // Like the original, no answering motor at all counts as the newest version
        self.fun_v = if oldest >= protocol::combine_version(4, 4, 6) {
            protocol::FUN_V5
        } else if oldest >= protocol::combine_version(4, 2, 3) {
            protocol::FUN_V4
        } else if oldest >= protocol::combine_version(4, 2, 2) {
            protocol::FUN_V3
        } else if oldest >= protocol::combine_version(4, 2, 0) {
            protocol::FUN_V2
        } else {
            protocol::FUN_V1
        };
        for i in 0..self.ports.len() {
            self.set_fun_v(i, self.fun_v).await;
        }
        tracing::info!("fun_v = {}", self.fun_v);
        let mut previous = 0u8;
        for m in &self.motors {
            let major = m.version.lock().major;
            if major == 5 && previous != 0 && major != previous {
                bail!("Inconsistent motor firmware versions!");
            }
            previous = major;
            if major == 5 {
                *m.motor_type.lock() = MotorType::General;
            }
        }
        Ok(())
    }

    async fn set_fun_v(&mut self, i: usize, v: FunVersion) {
        self.ports[i].tx.single(cmd::FUN_V, v);
        for _ in 0..1000 {
            self.ports[i].send();
            self.sleep_ms(20).await;
            if self.ports[i].state.lock().fun_v == v {
                return;
            }
        }
        tracing::error!("CANboard({}) CANport({}) fun_v error!", self.ports[i].board, self.ports[i].index);
    }

    /// Complete initialization (constructor of the original robot)
    async fn init(&mut self) -> Result<()> {
        self.open_ports().await?;
        self.set_port_motor_num().await;
        if self.slave_v >= 4.1 {
            self.fdcan_reset().await;
        }
        if self.slave_v < 4.0 {
            self.fun_v = protocol::FUN_V1;
            self.check_connection_position().await;
        } else {
            self.fun_v = protocol::FUN_V2;
            self.check_connection_version().await?;
        }
        if self.config.control_type == 12 && self.fun_v < protocol::FUN_V5 {
            tracing::error!("Motor firmware is too old for control_type 12.");
        }
        if self.fun_v == protocol::FUN_V1 && self.config.control_type != 0 {
            tracing::warn!(
                "Old firmware (fun_v1) detected — state polling will send velocity(0) commands which may interfere with position control."
            );
        }
        tracing::info!("Robot has {} motors. Robot init complete.", self.motors.len());
        Ok(())
    }

    fn motor(&self, name: &str) -> Option<(usize, Arc<Motor>)> {
        self.ports
            .iter()
            .enumerate()
            .find_map(|(i, p)| p.motors.iter().find(|m| m.config.name == name).map(|m| (i, m.clone())))
    }

    fn warn_unknown(&self, what: &str, name: &str) {
        let now = self.node.clock().now().as_secs_f64();
        if self.throttle.ready(&format!("unknown {name}"), now, 5.0) {
            tracing::warn!("{what}: joint '{name}' not found — ignoring");
        }
    }

    fn write_command(&mut self, port: usize, m: &Motor, position: f32, kp: f32, kd: f32) {
        let id_max = self.ports[port].id_max();
        let motor_type = *m.motor_type.lock();
        if motor::write_pos_vel_tqe_kp_kd2(
            &mut self.ports[port].tx,
            id_max,
            m.config.id,
            motor_type,
            position,
            0.0,
            0.0,
            kp,
            kd,
        ) {
            let now = self.node.clock().now().as_secs_f64();
            if self.throttle.ready("gain saturation", now, 1.0) {
                tracing::info!("PID gain of {} has reached the saturation limit.", m.config.name);
            }
        }
    }

    /// `jointCommandCallback`
    fn joint_command(&mut self, msg: &bitbots_msgs::JointCommand) {
        let n = msg.joint_names.len();
        if n == 0 {
            return;
        }
        for (field, len) in [
            ("positions", msg.positions.len()),
            ("velocities", msg.velocities.len()),
            ("max_torques", msg.max_torques.len()),
        ] {
            if (field == "positions" || len != 0) && len != n {
                tracing::error!("JointCommand: joint_names length ({n}) != {field} length ({len}) — ignoring");
                return;
            }
        }
        for (i, name) in msg.joint_names.iter().enumerate() {
            let Some((port, m)) = self.motor(name) else {
                self.warn_unknown("JointCommand", name);
                continue;
            };
            let gain = |values: &[f64], default: f32| match values.get(i) {
                Some(&v) if v > 0.0 => v as f32,
                _ => default,
            };
            let (kp, kd) = (gain(&msg.kp, m.config.default_kp), gain(&msg.kd, m.config.default_kd));
            self.write_command(port, &m, msg.positions[i] as f32, kp, kd);
        }
        self.send_all();
    }

    /// `torqueCallback`
    fn torque(&mut self, msg: &bitbots_msgs::JointTorque) {
        if msg.joint_names.len() != msg.on.len() {
            tracing::error!(
                "JointTorque: joint_names length ({}) != on length ({}) — ignoring",
                msg.joint_names.len(),
                msg.on.len()
            );
            return;
        }
        let mut send = false;
        for (name, &on) in msg.joint_names.iter().zip(&msg.on) {
            let Some((port, m)) = self.motor(name) else {
                self.warn_unknown("JointTorque", name);
                continue;
            };
            let position = m.feedback.lock().position;
            if on {
                if self.torque_off.remove(name) {
                    // Re-enable without moving the joint
                    self.write_command(port, &m, position, m.config.default_kp, m.config.default_kd);
                    send = true;
                }
            } else {
                self.torque_off.insert(name.clone());
                self.write_command(port, &m, position, 0.000_000_1, 0.000_000_1);
                send = true;
            }
        }
        if send {
            self.send_all();
        }
    }

    /// `publishJointStates`: requests new states and publishes the latest ones
    fn joint_states(&mut self, publisher: &Publisher<sensor_msgs::JointState>) -> Result<()> {
        self.request_states();
        let mut js = sensor_msgs::JointState { header: Some(self.node.clock().now().header("")), ..Default::default() };
        for m in &self.motors {
            let fb = *m.feedback.lock();
            js.name.push(m.config.name.clone());
            js.position.push(fb.position as f64);
            js.velocity.push(fb.velocity as f64);
            js.effort.push(fb.torque as f64);
        }
        publisher.publish(&js)
    }

    fn has_error(&self) -> bool {
        self.ports.iter().any(|p| p.error.load(Ordering::Relaxed))
    }

    fn close_ports(&mut self) {
        // Stop all readers first, so they finish their pending reads (up to one second) in parallel
        for p in &self.ports {
            p.running.store(false, Ordering::Relaxed);
        }
        for p in &mut self.ports {
            p.close();
        }
        self.ports.clear();
        self.motors.clear();
    }

    /// Reconnects after a serial error (`check_error`): waits until the devices are back, then initializes again
    async fn recover(&mut self) {
        tracing::error!("Serial error detected.");
        self.close_ports();
        loop {
            let present = (0..8).filter(|i| std::path::Path::new(&format!("/dev/ttyACM{i}")).exists()).count();
            if present >= 4 {
                tracing::info!("All devices found ({present}), reconnecting in 5 s.");
                self.sleep_ms(5000).await;
                let result = async {
                    self.open_ports().await?;
                    self.set_port_motor_num().await;
                    self.check_connection_version().await
                }
                .await;
                match result {
                    Ok(()) if !self.has_error() => {
                        tracing::info!("Reconnect complete.");
                        return;
                    }
                    Ok(()) => tracing::error!("Serial error during the reconnect"),
                    Err(e) => tracing::error!("Reconnect failed: {e:#}"),
                }
                self.close_ports();
            } else {
                tracing::error!("Found {present} device(s), cannot find 4 motor serial ports — check USB connections.");
            }
            self.sleep_ms(1000).await;
        }
    }

    /// Stops all motors (`set_stop`)
    fn stop(&mut self) {
        for p in &mut self.ports {
            p.tx.single(cmd::STOP, 0x7f);
            p.send();
        }
    }
}

impl Drop for Robot {
    fn drop(&mut self) {
        if !self.ports.is_empty() {
            tracing::info!("Stopping all motors.");
            self.stop();
        }
        self.close_ports();
    }
}

/// Diagnostics of the motors (`motorDiagnostic` with the merge rules of `diagnostic_updater`)
struct Diagnostics {
    config: DiagnosticsConfig,
    overload_since: HashMap<String, f64>,
}

fn status(level: u8, name: &str, message: &str, hardware_id: &str) -> diagnostic_msgs::DiagnosticStatus {
    diagnostic_msgs::DiagnosticStatus {
        level: level as u32,
        name: name.into(),
        message: message.into(),
        hardware_id: hardware_id.into(),
        values: Vec::new(),
    }
}

/// `DiagnosticStatusWrapper::mergeSummary`
fn merge(s: &mut diagnostic_msgs::DiagnosticStatus, level: u32, message: &str) {
    if level > 0 && s.level > 0 {
        if !s.message.is_empty() {
            s.message.push_str("; ");
        }
        s.message.push_str(message);
    } else if level > s.level {
        s.message = message.into();
    }
    s.level = s.level.max(level);
}

fn kv(key: &str, value: impl ToString) -> diagnostic_msgs::KeyValue {
    diagnostic_msgs::KeyValue { key: key.into(), value: value.to_string() }
}

impl Diagnostics {
    fn report(&mut self, node_name: &str, motors: &[Arc<Motor>], now: f64) -> Vec<diagnostic_msgs::DiagnosticStatus> {
        use diagnostic_msgs::DiagnosticStatus as S;
        motors
            .iter()
            .map(|m| {
                let name = &m.config.name;
                let fb = *m.feedback.lock();
                let title = format!("{node_name}: DS {name}");
                let age = now - fb.time;
                if fb.time == 0.0 || age > self.config.connection_timeout {
                    let mut s = status(S::STALE as u8, &title, "No CAN data", name);
                    s.values.push(kv("last_update_age_s", age));
                    return s;
                }
                let mut s = status(S::OK as u8, &title, "OK", name);
                if fb.fault != 0 {
                    merge(&mut s, S::ERROR, &format!("Fault 0x{:02x}", fb.fault));
                }
                if (fb.torque as f64).abs() > self.config.torque_overload_threshold {
                    let since = *self.overload_since.entry(name.clone()).or_insert(now);
                    if now - since >= self.config.torque_overload_duration {
                        merge(&mut s, S::WARN, &format!("Torque overload ({} N·m)", fb.torque as i32));
                    }
                } else {
                    self.overload_since.remove(name);
                }
                s.values.push(kv("torque_nm", fb.torque));
                s.values.push(kv("fault_code", fb.fault));
                s.values.push(kv("mode", fb.mode));
                s
            })
            .collect()
    }
}

fn main() -> Result<()> {
    bitbots_core::run("robot_node", |node| async move {
        let params = node.params::<Config>()?.get();
        let path: PathBuf = if params.robot_description.is_empty() {
            bitbots_launch::find_package("bitbots_livelybot")?.join("config/robot.yaml")
        } else {
            params.robot_description.clone().into()
        };
        let config = RobotConfig::load(&path)?;
        tracing::info!(
            "Robot name: {}, CAN boards: {}, serial type: {}",
            config.robot_name,
            config.boards.len(),
            config.serial_type
        );
        let mut robot = Robot {
            node: node.clone(),
            config,
            serial_devices: params.serial_devices.clone(),
            ports: Vec::new(),
            motors: Vec::new(),
            fun_v: protocol::FUN_V1,
            slave_v: 3.0,
            torque_off: HashSet::new(),
            throttle: Arc::new(Throttle(Mutex::new(HashMap::new()))),
        };
        robot.init().await.context("Initialization of the motors failed")?;

        let joint_states = node.publisher::<sensor_msgs::JointState>("joint_states", Qos::sensor().depth(10)).await?;
        let diagnostics_pub =
            node.publisher::<diagnostic_msgs::DiagnosticArray>("/diagnostics", Qos::default()).await?;
        let commands = node.subscriber::<bitbots_msgs::JointCommand>("joint_command", Qos::control().depth(1)).await?;
        let torques =
            node.subscriber::<bitbots_msgs::JointTorque>("set_torque_individual", Qos::default().depth(10)).await?;
        let mut diagnostics = Diagnostics { config: params.diagnostics.clone(), overload_since: HashMap::new() };
        let mut poll = node.clock().interval(Duration::from_millis(10));
        let mut diag_timer = node.clock().interval(Duration::from_secs(1));
        let node_name = node.name().trim_start_matches('/').to_string();
        loop {
            tokio::select! {
                msg = commands.recv() => robot.joint_command(&msg),
                msg = torques.recv() => robot.torque(&msg),
                _ = poll.tick() => {
                    if robot.has_error() {
                        robot.recover().await;
                        continue;
                    }
                    robot.joint_states(&joint_states)?;
                }
                now = diag_timer.tick() => {
                    let status = diagnostics.report(&node_name, &robot.motors, now.as_secs_f64());
                    diagnostics_pub.publish(&diagnostic_msgs::DiagnosticArray { header: Some(now.header("")), status })?;
                }
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn diagnostic_summary_merges_like_diagnostic_updater() {
        let mut s = status(0, "x", "OK", "x");
        merge(&mut s, 2, "Fault 0x01");
        assert_eq!((s.level, s.message.as_str()), (2, "Fault 0x01"));
        merge(&mut s, 1, "Torque overload (12 N·m)");
        assert_eq!((s.level, s.message.as_str()), (2, "Fault 0x01; Torque overload (12 N·m)"));
    }

    #[test]
    fn usb_ids_of_the_boards() {
        assert_eq!(board_port_count(0xCAF1, 0xFFFF), Some(4));
        assert_eq!(board_port_count(0xCAE1, 0xFFFF), Some(7));
        assert_eq!(board_port_count(0x5953, 0x5543), None);
    }
}
