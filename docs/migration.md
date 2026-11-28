# Migration from ROS 2 to the core stack

The stack moves from ROS 2 to `bitbots_core` (Rust runtime on zenoh with protobuf messages and Python bindings,
see `src/bitbots_core/README.md`). The overall structure, the data flow between the nodes and the algorithms stay
the same; packages map to crates (Rust) or Python packages using `bitbots_core`. During the migration the ROS 2
environment stays available (`pixi.toml` feature `core` still contains the ROS dependencies), but the two stacks do
not talk to each other, so a pipeline has to be ported as a whole before it runs on the new stack.

## Porting a C++ package to Rust

1. Add a `Cargo.toml` in the package directory and the crate to the workspace `Cargo.toml`. Remove
   `CMakeLists.txt`, `package.xml` and the C++ sources once the Rust version is complete.
2. Parameters: convert the `generate_parameter_library` YAML into `#[derive(Params)]` structs (descriptions,
   bounds, `read_only`). Keep the existing parameter files; ROS 2 style files load unchanged.
3. Node structure: create publishers/subscribers/services in `main`, then one `tokio::select!` loop over the timer,
   the subscriptions, the services and `params.changed()`. Move CPU heavy loops to rayon.
4. Time: use `node.clock()` only. `rclcpp::Time(0)` lookups become `tf.lookup_latest(..)`.
5. Messages: replace `sensor_msgs/Image`, `CameraInfo`, `PointCloud2`, `visualization_msgs/Marker(Array)`,
   `nav_msgs/OccupancyGrid` and `tf2_msgs/TFMessage` by their Foxglove equivalents (`RawImage`,
   `CameraCalibration`, `PointCloud` with `bitbots_core::pointcloud`, `SceneUpdate`, `Grid`, `FrameTransforms`).
6. Launch: convert the XML launch file to `launch/<name>.launch.yaml` (see `bitbots_launch`).
7. Tests: port the unit tests; add an offline test of the algorithm where possible (see `bitbots_localization`).

## Porting a Python package

Only the ROS interfaces change; the logic stays as it is.

| rclpy / ROS | bitbots_core |
|---|---|
| `rclpy.init()`, `class X(Node)`, `super().__init__(name)` | `node = Node(name)` (command line arguments are parsed from `sys.argv`) |
| `from geometry_msgs.msg import Pose` | `from bitbots_core.msgs.geometry_msgs import Pose` |
| `Srv.Request()`, `Action.Goal()` | unchanged (`ResetFilter.Request()`, `Kick.Goal()`) |
| `create_publisher(T, topic, qos)` | `node.publisher(topic, T, qos)` |
| `create_subscription(T, topic, cb, qos)` | `node.subscribe(topic, T, cb, qos)` |
| `create_timer(period, cb)` | `node.timer(period, cb)` (clock time) |
| `create_service(T, name, cb)` / `create_client(T, name)` | `node.service(name, T, cb)` / `node.client(name, T)` (`call`, `call_async`) |
| `ActionServer` / `ActionClient` | `node.action_server(name, T, execute)` / `node.action_client(name, T)` |
| `declare_parameter(...)`, `get_parameter(...).value` | dataclass with `param(...)` fields, `node.params(Config).value` |
| `get_parameters_from_other_node(node, "/parameter_blackboard", ...)` | `node.blackboard.get("field.size.x")` |
| `get_clock().now()`, `Time`, `Duration` | `node.now()`, `bitbots_core.Time`, `bitbots_core.Duration` |
| `tf2_ros.Buffer`, `lookup_transform`, `transform` | `node.tf.lookup_transform(..)`, `node.tf.transform(msg, frame)` |
| `tf2_geometry_msgs.do_transform_pose`, `ros2_numpy.numpify` | `bitbots_core.geometry` |
| `TransformBroadcaster` | `node.tf_broadcaster` / `node.static_tf_broadcaster` |
| `get_logger().info(..)` | `node.log.info(..)` (also the `logging` module) |
| `rclpy.spin(node)` with `SingleThreadedExecutor` / `EventsExecutor` | `Node(name, mode="single")`, `node.spin()` |
| `MultiThreadedExecutor` with a callback group per entity | `Node(name)` (default `mode="threaded"`: one thread per subscription/timer/service) |
| asyncio based nodes | `Node(name, mode="async")` inside `async def main()`, `await node.run()`, `run_async(main)` |
| `tf_buffer.lookup_transform` inside a coroutine | `await node.tf.lookup_transform_async(..)`, also `client.acall`, `action_client.asend_goal`, `goal.aresult`, `node.clock.asleep`, `async for msg in node.subscription(..)` |

Choose the mode matching the executor the package used, so the callback concurrency stays the same.

Messages support ROS-style mutation (`msg.pose.position.x = 1.0`, `msg.points.append(p)`) and keyword
construction (`Pose(position=Point(x=1.0))`). Prefer keyword construction for new code.

Python packages use a `pyproject.toml`. In launch files, `python: <package>.<module>` puts the package on the
`PYTHONPATH` automatically.

## Tooling replacements

| ROS 2 | core stack |
|---|---|
| `rmw_zenohd` | `bb router` / `pixi run router` |
| `ros2 topic list/echo/pub/hz/bw/info` | `bb topic list/echo/pub/hz/bw/info`, plus `bb topic latency` |
| `ros2 node`, `ros2 service`, `ros2 param`, `ros2 interface` | `bb node`, `bb service`, `bb param`, `bb interface` |
| `ros2 launch` | `bb launch <package> <file>.launch.yaml name:=value` |
| `ros2 bag record/play/info` | `bb record/play/info` (MCAP, readable by Foxglove and Lichtblick) |
| RViz2 | `pixi run viz` (viser) |
| rqt (graph, plot, reconfigure, console, service caller) | `pixi run web` |

## Status

| Package | Language | Status |
|---|---|---|
| `bitbots_behavior/bitbots_blackboard` | Python | to port |
| `bitbots_behavior/bitbots_body_behavior` | Python | to port |
| `bitbots_misc/bitbots_bringup` | Python | to port |
| `bitbots_misc/bitbots_diagnostic` | Python | to port |
| `bitbots_misc/bitbots_docs` | Python | to port |
| `bitbots_misc/bitbots_education` | Python | to port |
| `bitbots_misc/bitbots_extrinsic_calibration` | C++ | to port |
| `bitbots_misc/bitbots_ipm` | Python | to port |
| `bitbots_misc/bitbots_parameter_blackboard` | Python | node **replaced** by bitbots_blackboard_server, configs unchanged |
| `bitbots_misc/bitbots_player_state` | Python | to port |
| `bitbots_misc/bitbots_robot_description` | config/interfaces | to port |
| `bitbots_misc/bitbots_teleop` | Python | to port |
| `bitbots_misc/bitbots_tts` | Python | to port |
| `bitbots_misc/bitbots_utils` | Python, C++ | to port |
| `bitbots_misc/bitbots_whistle_detector` | Python | to port |
| `bitbots_misc/system_monitor` | Python | to port |
| `bitbots_motion/bitbots_animation_rqt` | Python | to port |
| `bitbots_motion/bitbots_animation_server` | Python | to port |
| `bitbots_motion/bitbots_emergency` | C++ | to port |
| `bitbots_motion/bitbots_hcm` | Python, C++ | to port |
| `bitbots_motion/bitbots_head_mover` | C++ | to port |
| `bitbots_motion/bitbots_rl_motion` | Python | to port |
| `bitbots_motion/bitbots_splines` | Python, C++ | to port |
| `bitbots_msgs` | Python | **ported** (protobuf, ROS definitions kept until all consumers are ported) |
| `bitbots_navigation/bitbots_localization_handler` | Python | to port |
| `bitbots_navigation/bitbots_odometry` | Python, C++ | to port |
| `bitbots_navigation/bitbots_path_planning` | Python | to port |
| `bitbots_robot/piplus_animations` | config/interfaces | to port |
| `bitbots_robot/piplus_description` | config/interfaces | to port |
| `bitbots_simulation/bitbots_mujoco_sim` | Python | to port |
| `bitbots_team_communication/bitbots_team_communication` | Python, C++ | to port |
| `bitbots_team_communication/bitbots_team_data_sim_rqt` | Python | to port |
| `bitbots_vision` | Python, C++ | to port |
| `bitbots_world_model/bitbots_ball_filter` | Python | to port |
| `lib/audio_common/audio_common` | C++ | to port |
| `lib/audio_common/audio_common_msgs` | config/interfaces | to port |
| `lib/biped_interfaces` | config/interfaces | to port |
| `lib/bitbots_tf_buffer` | Python, C++ | **replaced** by `bitbots_core::tf` / `node.tf` |
| `lib/domain_bridge` | C++ | obsolete (zenoh routers connect domains/robots) |
| `lib/dynamic_stack_decider/dynamic_stack_decider` | Python | to port |
| `lib/dynamic_stack_decider/dynamic_stack_decider_visualization` | Python | to port |
| `lib/game_controller_hsl/game_controller_hsl` | Python | to port |
| `lib/game_controller_hsl/game_controller_hsl_interfaces` | config/interfaces | to port |
| `lib/humanoid_base_footprint` | C++ | to port |
| `lib/imu_tools/imu_complementary_filter` | Python, C++ | to port |
| `lib/imu_tools/imu_filter_madgwick` | Python, C++ | to port |
| `lib/imu_tools/imu_tools` | config/interfaces | to port |
| `lib/imu_tools/rviz_imu_plugin` | C++ | to port |
| `lib/ipm/ipm_image_node` | Python | to port |
| `lib/ipm/ipm_interfaces` | config/interfaces | to port |
| `lib/ipm/ipm_library` | Python | to port |
| `lib/ipm/ipm_service` | Python | to port |
| `lib/particle_filter` | C++ | **ported** into bitbots_localization (`filter.rs`) |
| `lib/ros2_numpy` | Python | **replaced** by `bitbots_core.geometry` |
| `lib/ros2_python_extension/ros2_python_extension` | C++ | to port |
| `lib/rot_conv_lib` | C++ | to port |
| `lib/soccer_field_map_generator/soccer_field_map_generator` | Python | to port |
| `lib/soccer_interfaces/soccer_geometry_msgs` | config/interfaces | to port |
| `lib/soccer_interfaces/soccer_interfaces` | config/interfaces | to port |
| `lib/soccer_interfaces/soccer_model_msgs` | config/interfaces | to port |
| `lib/soccer_interfaces/soccer_vision_2d_msgs` | config/interfaces | to port |
| `lib/soccer_interfaces/soccer_vision_3d_msgs` | config/interfaces | to port |
| `lib/soccer_interfaces/soccer_vision_attribute_msgs` | config/interfaces | to port |
| `lib/soccer_ipm/soccer_ipm` | Python | to port |
| `lib/soccer_vision_3d_rviz_markers` | Python | **replaced** by bitbots_viz (soccer vision displays) |
| `lib/udp_bridge` | Python | to port (or replace by a zenoh router link between robot and PC) |

Notes on the remaining packages:
- `lib/dynamic_stack_decider` (and its visualization) is plain Python; only its ROS debug publishing needs the new
  API. Port it together with `bitbots_blackboard`/`bitbots_body_behavior`, which use it.
- `lib/game_controller_hsl` and `bitbots_team_communication` contain UDP/protobuf code that stays; only the node
  interfaces change.
- `bitbots_vision`, `bitbots_odometry`, `bitbots_head_mover`, `bitbots_splines`, `bitbots_emergency` and the C++
  parts of `bitbots_hcm` are ported to Rust like `bitbots_localization`.
- `lib/livelybot_hardware_sdk` (hardware) and `lib/zed-ros2-*` (ZED SDK) need a hardware bridge; these are ported
  last and validated on the robot.
