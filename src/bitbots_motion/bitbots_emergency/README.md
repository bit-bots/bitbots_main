# bitbots_emergency

Fail safe emergency button that switches off the motor power of a robot. If the continuous signal is interrupted (lost
connection, release of the button), the motor power is switched off.

- `emergency_publisher` runs on your machine: `src/bitbots_motion/bitbots_emergency/scripts/publisher.sh <robot>`
  connects to the robot (like `scripts/bind_robot.sh`) and, after 3 seconds, sends a heartbeat as long as space is held
  down.
- `emergency_listener` runs on the robot (`bb launch bitbots_emergency emergency_listener.launch.yaml`). It waits for
  the first heartbeat; when the heartbeats stop for more than 500 ms, it switches off the motor power via the power
  board (`/power_switch_control`).
