## General

The package contains a framework which is a capsule for the application of policies on a robot.

## Framework structure

The code is divided in five sections: Configs, Handlers, Nodes, Launch and rest.

The Nodes-folder contains all relevant ROS-Nodes regarding policy models. These nodes are responsible for starting the policies correctly, feeding them with correct data, defining in which robot states they are allowed to publish and publishing their outputs correctly.
The name of the node describes for which kind of policy it is suitable. 
The RL Node is a special case. All other nodes are kids of the RL Node. It centralizes the execution loop and minimizes boiler plate code. 

The Handlers-folder contains all handlers. A handler is a specific type of object which is responsible for processing (subscribed) external data such that they are comprehensible for the policy models. All handlers are kids of the Handler class.

The Configs-folder contains all robot/policy specific configurations. Files in the Configs-folder should be in .yaml-format. They also contain the paths to the onnx-policy models.

The Launch-folder contains a launch file which starts all relevant policy nodes.

phase.py and previous_action.py are two files, which do not fall in any of the aforementioned categories. 
phase.py defines a Phase object, which is responsible for the phase management. previous_action.py defindes a PreviousAction object, which is responsible for saving and provide the previous action.
Both files are located in the bitbots_rl_motion folder. 

## Execution

For proper starting you need a policy model and a config file. The config file should have the same structure as the wolfgang_dribbling_model_config.yaml file.
Furthermore, you have to create or adjust a node file to your needs. walk_node.py can be used for orientation. If chages are conducted on the RL_Node class, it should be announced.
Finally, you define which nodes and policies you wanna use in the launch file.

## Testing 

Tests are designed to check basic functionality of the existing models and import correctness of the config files. 
MyPi test checks whether type errors exist.

## Measuring RL Walk Range

The `measure_walk_range` tool evaluates an RL walk policy in headless MuJoCo (using the robot model from `bitbots_mujoco_sim` and the ONNX policy + ROS parameter YAML from `bitbots_rl_motion`) to measure how far `cmd_vel` can be pushed without falling over and what actual velocity is achieved. It supports `piplus_amp_walk_node` (the default), `walk_node`, and `mjlab_walk_node` configs (auto-detected from the YAML).

Starting from a configurable stance (defaulting to the `walkready` animation from `piplus_animations`, followed by letting the walk policy settle), it resets to the settled snapshot for each trial, sweeps `cmd_vel` outward along each requested ray until the robot falls or reaches the search bound, binary-searches the stability boundary, and records the commanded vs. achieved heading-frame velocity curve. For policies that define `command.min` / `command.max` bounds (such as `piplus_amp_walk_node`), command clipping is disabled by default so the full stability range of the policy can be measured; pass `--clip-command` to match the deployed node's command clipping.

### Example usage

```bash
# Default planar envelope + yaw sweep on the default AMP walk policy (terminal summary only)
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range

# Cardinal axes only, saving JSON, CSV, and matplotlib plots
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range \
  --preset axes --output-dir /tmp/walk_range

# Evaluate the playground walk policy instead of the default AMP walk policy
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range \
  --config src/bitbots_motion/bitbots_rl_motion/configs/playground_walk_model.yaml \
  --preset planar --output-dir /tmp/walk_range_playground

# Full sweep (planar + yaw + combined turning/walking) with default simulator IMU noise
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range \
  --preset all --sim-noise --trials 3 --output-dir /tmp/walk_range_noisy

# Custom 3D cmd_vel rays with node-level command clipping enabled
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range \
  --clip-command --ray diag_turn:1,0.5,0.5 --output-dir /tmp/walk_range_custom

# Full 3D valid envelope sweep across yaw-rate slices (with desktop notification when finished)
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range \
  --preset envelope --sim-noise --trials 3 --notify --output-dir ~/results/amp_walk_envelope
```

### Valid Walk Envelope and Teleop Clamping

When `--preset envelope` (or any preset containing planar translational rays) is run with an output directory, `measure_walk_range` writes `walk_envelope.json` alongside `results.json`, prints and saves fitted 4-parameter turn-coupled ellipse parameters for `bitbots_teleop` (`fit_teleop_envelope`), and plots both `theta_envelope_slices.png` and `teleop_envelope_fit.png`. A velocity command is considered valid when the robot stays upright across trials and its achieved linear and angular velocities stay within the configured tracking tolerances (see `ValidityCriteria` in `bitbots_rl_motion/evaluation/envelope.py` and the `--valid-*` CLI flags).

Downstream consumers such as `bitbots_teleop` can load `walk_envelope.json` via `bitbots_rl_motion.evaluation.envelope.WalkEnvelope` (which has no ROS or MuJoCo dependencies) and clamp commanded velocities with rotation prioritized first and translational direction preserved second:

```python
from pathlib import Path
from bitbots_rl_motion.evaluation.envelope import WalkEnvelope

envelope = WalkEnvelope.load(Path("~/results/amp_walk_envelope/walk_envelope.json"))
# Curried form: theta -> (x, y) -> (clamped_theta, clamped_x, clamped_y)
theta_c, vx_c, vy_c = envelope.for_theta(cmd_theta)(cmd_vx, cmd_vy)
# Or direct clamping / normalized joystick axis mapping in [-1, 1]
theta_c, vx_c, vy_c = envelope.clamp(cmd_theta, cmd_vx, cmd_vy)
theta_j, vx_j, vy_j = envelope.map_joystick(joy_theta, joy_x, joy_y)
```

You can also recompute a `WalkEnvelope` from a saved `results.json` with stricter or looser `ValidityCriteria` without re-running simulations via `WalkEnvelope.from_results_json(...)`.

Pass `--notify` to either `measure_walk_range` or `measure_kick_range` to send a desktop notification via `notify-send` when a full evaluation run completes.

Run `pixi run -e default ros2 run bitbots_rl_motion measure_walk_range --help` for all stance, sweep, validity, fall-detection, and output options.

## Measuring RL Kick Policies

The `measure_kick_range` tool evaluates an RL kick policy in headless MuJoCo (with the robot model and ball parameters from `bitbots_mujoco_sim`) by systematically varying the relative starting ball position `(x, y)`, commanded kick angle, and commanded kick strength. It supports `piplus_amp_kick_node` (the default) and `kick_ball_node` configs (auto-detected from the YAML).

Before kicking, it prepares a starting stance (defaulting to `walkready` settled with the default walk policy, or static stance with `--settle-duration 0`), then resets to that snapshot for every scenario, places the ball at the requested relative pose, executes the kick policy, and records survival, contact time, peak ball speed, launch angle accuracy, and ball displacement.

### Example usage

```bash
# Overview sweep (2D ball grid + angle sweep + strength sweep) with JSON, CSV, and plots
pixi run -e default ros2 run bitbots_rl_motion measure_kick_range --output-dir /tmp/kick_range

# Dense 2D ball-position workspace heatmap
pixi run -e default ros2 run bitbots_rl_motion measure_kick_range \
  --preset ball_grid --ball-x 0.2:0.9:0.1 --ball-y -0.4:0.4:0.1 --output-dir /tmp/kick_grid

# Full 360-degree angle sweep and strength calibration sweep
pixi run -e default ros2 run bitbots_rl_motion measure_kick_range \
  --preset angles --angles -180:165:15 --output-dir /tmp/kick_angles

# Evaluate the legacy kick_ball_node policy
pixi run -e default ros2 run bitbots_rl_motion measure_kick_range \
  --config src/bitbots_motion/bitbots_rl_motion/configs/kick_ball_model.yaml \
  --preset overview --output-dir /tmp/kick_ball
```

Run `pixi run -e default ros2 run bitbots_rl_motion measure_kick_range --help` for all stance, sweep, fall-detection, and output options.

## Full-System Kick Evaluation (Vision + IPM + Ball Filter)

While `measure_kick_range` feeds ground-truth ball positions directly to the policy, `measure_kick_system` evaluates the kick end-to-end with the actual ROS 2 perception pipeline running in an isolated local ROS domain:

- Renders `head_camera` images from the textured `kid_field.xml` MuJoCo soccer field.
- Publishes `/clock`, `/joint_states`, `/imu/data`, camera images, and `CameraInfo` step-locked to the real `robot_state_publisher`, extrinsic calibration transforms, `humanoid_base_footprint`, `bitbots_odometry`, `bitbots_vision` (RF-DETR), `soccer_ipm`, and `bitbots_ball_filter` nodes.
- Feeds the real filtered ball estimate transformed via TF2 into the kick policy (matching `piplus_amp_kick_node`) and supports configurable head tracking (`--head-mode track_ball|gt_track|fixed`).
- Records both kick performance and perception diagnostics (acquisition rate, vision detection rate, IPM projection rate, IPM Euclidean error and `(x, y)` bias, filtered ball error, and ball-loss aborts), and plots `vision_ipm_error_map.png` and `vision_error_vs_kick_accuracy.png` alongside the kick plots.

### Example usage

```bash
# Full-system overview sweep (2D ball grid + angle sweep + strength sweep) with vision, IPM, and ball filter
pixi run -e default ros2 run bitbots_rl_motion measure_kick_system \
  --preset overview --sim-noise --trials 3 --notify --output-dir ~/results/amp_kick_system

# Compare head tracking modes or custom vision/IPM configs on a 2D ball grid
pixi run -e default ros2 run bitbots_rl_motion measure_kick_system \
  --preset ball_grid --head-mode fixed --output-dir ~/results/amp_kick_system_fixed_head

# Resume an interrupted full-system kick evaluation without repeating base parameters
pixi run -e default ros2 run bitbots_rl_motion measure_kick_system --resume ~/results/amp_kick_system
```

Run `pixi run -e default ros2 run bitbots_rl_motion measure_kick_system --help` for all vision, IPM, head-tracking, sweep, and output options.

## Kick Envelope and Inverse Mapping

Both `measure_kick_range` and `measure_kick_system` support `--preset envelope` (a 4D sweep over relative ball `(x, y)`, kick angle, and kick strength) and automatically roll the ball out to its resting location on the pitch after each kick follow-through.

Whenever a run covers multiple angles and strengths with an output directory, the tool writes `kick_envelope.json` alongside `results.json` and generates `kick_envelope_workspace.png` and `kick_envelope_mapping.png`. Downstream consumers (such as behavior) can load `kick_envelope.json` via `bitbots_rl_motion.evaluation.kick_envelope.KickEnvelope` (no ROS or MuJoCo dependencies) to map `(target_xy, ball_xy) -> (kick_strength, kick_angle_deg)` in the robot's heading frame, automatically compensating for systematic angular bias and nonlinear roll-out distance:

```python
from pathlib import Path
from bitbots_rl_motion.evaluation.kick_envelope import KickEnvelope

envelope = KickEnvelope.load(Path("~/results/amp_kick_envelope/kick_envelope.json"))

# Strict lookup: returns (kick_strength, kick_angle_deg) or None if unreachable
cmd = envelope.map_kick(target_xy=(3.5, 0.5), ball_xy=(0.35, -0.05))

# Or clamp out-of-range targets (preserving target direction first, then nearest boundary)
res = envelope.query(target_xy=(12.0, 0.0), ball_xy=(0.35, -0.05), clamp=True)

# Curried lookup for a fixed relative ball pose
mapper = envelope.for_ball((0.35, -0.05))
cmd = mapper((3.5, 0.5))
```

```bash
# Fast parallel ground-truth kick envelope sweep
pixi run -e default ros2 run bitbots_rl_motion measure_kick_range \
  --preset envelope --sim-noise --trials 3 --notify --output-dir ~/results/amp_kick_envelope

# Full-system vision + IPM kick envelope sweep
pixi run -e default ros2 run bitbots_rl_motion measure_kick_system \
  --preset envelope --sim-noise --trials 3 --notify --output-dir ~/results/amp_kick_system_envelope
```

You can recompute `kick_envelope.json` and its plots from any saved `results.json` with adjusted `KickValidityCriteria` without re-running simulations via `reanalyze_kick_results(...)`.

### Envelope Accuracy and Headless-to-Vision Transfer Validation

Use `validate_kick_envelope` to sample reproducible off-grid random `(ball_xy, target_xy)` probes strictly inside a saved `kick_envelope.json`, look up the inverse kick command via `KickEnvelope.map_kick(...)`, and measure actual landing accuracy in the headless simulator (`--backend headless`), the full ROS 2 vision + IPM + ball-filter simulator (`--backend vision`), or both on the exact same probes (`--backend both`) to quantify headless-to-vision transferability:

```bash
# Fast off-grid accuracy check in the headless simulator
pixi run -e default ros2 run bitbots_rl_motion validate_kick_envelope \
  ~/results/amp_kick_envelope --backend headless -n 100 --workers 0 -o ~/results/amp_kick_envelope/probe_headless

# Paired headless vs vision transferability validation on the same random probes
pixi run -e default ros2 run bitbots_rl_motion validate_kick_envelope \
  ~/results/amp_kick_envelope --backend both -n 50 --max-distance 9.0 --sim-noise --workers 0 \
  -o ~/results/amp_kick_envelope/probe_transfer
```

In `--backend vision` / `--backend both`, commands are resolved from the vision-perceived filtered ball pose by default to measure true end-to-end transfer; pass `--command-from-gt-ball` for an ablation that looks up commands from ground-truth ball pose while still feeding perceived ball observations to the kick policy.

### Resumability and Adding Scenarios

`measure_walk_range`, `measure_kick_range`, and `measure_kick_system` all support resumable, crash-safe output directories when `--output-dir` or `--resume` is used:

- On startup, a `status.json` file is written atomically containing all base parameters (policy, model checksum, stance, fall criteria, noise, rollout timing) and the list of requested rays/scenarios.
- As each ray or scenario finishes, `status.json`, `results.json`, and the CSV files are updated atomically (temp-file + `fsync` + `os.replace`) so an interruption never leaves corrupt files on disk.
- Targeting a directory with a conflicting `status.json` (different model, stance, timing, fall/noise settings, or evaluation kind) is refused without modifying existing files.
- Targeting a directory with matching base parameters lets you add new rays or scenarios without re-running already completed ones.
- Pass `--resume DIR` (or `-o DIR --resume`) to continue an interrupted run or append new scenarios without repeating the base parameters:

```bash
# Resume an interrupted walk or kick run without repeating base parameters
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range --resume /tmp/walk_range
pixi run -e default ros2 run bitbots_rl_motion measure_kick_range --resume /tmp/kick_range

# Add more rays/scenarios to an existing folder with matching base parameters
pixi run -e default ros2 run bitbots_rl_motion measure_walk_range --resume /tmp/walk_range --preset turning_walk
pixi run -e default ros2 run bitbots_rl_motion measure_kick_range --resume /tmp/kick_range --preset angles
```
