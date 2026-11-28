# bitbots_livelybot

Hardware interface of the livelybot (Pi Plus) robot, ported from the vendor SDK `livelybot_hardware_sdk` (see the tag
`ros2-migration-basis`, `src/lib/livelybot_hardware_sdk`).

| Executable | Original | Interfaces |
|---|---|---|
| `robot_node` | `livelybot_serial/robot_node` | `joint_command` → motors, `set_torque_individual`, `joint_states` (100 Hz), `/diagnostics`, `/livelybot_real_real/<joint>_controller/state` |
| `yesense_imu_node` | `yesense_imu/yesense_imu_node` | `imu/data` |
| `power_node` | `livelybot_power/power_node` | CAN `can0`: `battery_*`, `bms_error`, `power_switch_state`, `power_detect_state`, `power_switch_control` |

`launch/lowlevel.launch.yaml` starts all three; `bitbots_bringup/launch/motion_standalone.launch.yaml` (`pixi run -e
robot motion`) starts them with the motion stack, the robot description and the diagnostic aggregator.

`config/robot.yaml` is the unchanged robot description of the SDK (CAN boards, ports, motor ids, models, default
gains).

## Behavior

The protocol, the unit conversions and the node logic follow the original:

- Serial ports of the CAN boards are found by their USB ids and mapped by `serial_id`.
- Startup: motor count per port (`SET_NUM`, also reads the board firmware), FDCAN reset (board firmware ≥ 4.1), motor
  versions and the protocol version (`fun_v`) from the oldest motor firmware; motors with firmware 5 use the generic
  torque model.
- Joint commands use mode 12 (`pos_vel_tqe_kp_kd2`) with velocity and torque 0 and the gains of the message (if > 0)
  or the defaults. Like the original, each port has one transmit buffer that is reset when the command changes, so
  motors that are not part of a command are sent as "unset" unless a previous command (without a state poll in
  between) set them.
- Every 10 ms the states are requested and the latest ones are published (one cycle old). Motors that never answered
  report the position 999.
- Torque off holds the current position with gains of 1e-7; torque on holds it with the default gains.
- Serial errors: all ports are closed, the node waits until 4 of `/dev/ttyACM0..7` exist, waits 5 s and initializes
  again. On shutdown all motors receive `STOP`.

The conversions and CRCs are checked against the original C++ code (`tests/golden`, regenerate with
`tests/golden/generate.sh`).

Differences to the original:

- Frames with a payload length above 256 bytes are rejected (the original overflowed its buffer), the parsers
  resynchronize on the next start byte after an error.
- During a reconnect no joint states are published and no commands are sent (the original raced with the cleared
  motor objects).
- The motor state topics are only published while someone subscribes to them.
- The power node reads the CAN frames without the 10 ms pause after every frame.
- `serial_devices` (empty on the robot) replaces the USB detection with given devices (tests with an emulated board).

Not ported (available at the tag): the service tools of `livelybot_bringup` (set zero, timeout, CAN board update,
motor feedback, move to zero, rerun), the OLED display (`livelybot_oled`), the configuration commands and raw data
topics of the IMU driver, `publish_joint_command.py`.

## Tests without hardware

```shell
pixi run cargo test -p bitbots_livelybot
```

`tests/fake_board.py` emulates the CAN board ports (pseudo terminals) and logs the received frames,
`tests/fake_imu.py` emulates the IMU:

```shell
python src/bitbots_lowlevel/bitbots_livelybot/tests/fake_board.py 6,6,4,4,2 /tmp/frames.jsonl   # prints the devices
python src/bitbots_lowlevel/bitbots_livelybot/tests/fake_imu.py 200                             # prints the device
robot_node -p "serial_devices:=[<devices>]"
yesense_imu_node -p yesense_port:=<device>
bb launch bitbots_bringup motion_standalone.launch.yaml hardware:=false
```

## First test on the robot

The motion stack moves the motors: the HCM plays the walk ready animation at startup. Hang the robot up or hold it
for the first tests.

1. Only the interfaces, no commands. On the robot:

   ```shell
   pixi run -e robot router
   pixi run -e robot bb launch bitbots_bringup hardware_check.launch.yaml
   ```

   This starts the hardware interface, the robot description (tf) and the diagnostic aggregator, but no motion
   stack, so nothing commands the motors. Check the startup log (board and motor versions, `fun_v`). On your machine
   (`source scripts/bind_robot.sh <robot>`): `bb topic hz /joint_states` (100 Hz), `bb topic hz /imu/data`, and
   `pixi run web` (http://localhost:8090): move the joints by hand and compare with the robot model in the Viz tab,
   check `/Robot/Servos` in the diagnostics.
2. Single joint: `bb topic pub /joint_command bitbots_msgs.JointCommand '{joint_names: [head_yaw_joint], positions: [0.2]}' --count 1`.
3. The motion stack: `pixi run -e robot motion`.
