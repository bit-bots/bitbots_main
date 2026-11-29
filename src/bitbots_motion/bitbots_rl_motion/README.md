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
```

Run `pixi run -e default ros2 run bitbots_rl_motion measure_walk_range --help` for all stance, sweep, fall-detection, and output options.
