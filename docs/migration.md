# Migration from ROS 2 to the core stack

The stack moved from ROS 2 to `bitbots_core` (Rust runtime on zenoh with protobuf messages and Python bindings,
see `src/bitbots_core/README.md`). The overall structure, the data flow between the nodes and the algorithms stay
the same; packages map to crates (Rust) or Python packages using `bitbots_core`. There is no ROS 2 interoperability,
so a pipeline has to be ported as a whole before it runs on the new stack.

## The ROS 2 reference

The ROS 2 code, including the packages that are not ported yet, is removed from this branch. The last ROS 2 state of
`main` that the migration is based on is tagged `ros2-migration-basis`. Check it out next to this workspace to read the
original of a package while porting it (it has its own pixi environment with ROS 2 to run the original):

```shell
git worktree add ../bitbots_ros2 ros2-migration-basis
```

Bring the package over from there (`git checkout ros2-migration-basis -- src/<path>`), port it as described below
and remove its ROS 2 files. Libraries imported with git-subrepo (`src/lib`) can be imported again from upstream.

## Porting a C++ package to Rust

1. Add a `Cargo.toml` in the package directory and the crate to the workspace `Cargo.toml`. Remove
   `CMakeLists.txt`, `package.xml` and the C++ sources once the Rust version is complete.
   Packages without code (configuration, descriptions) get a `package.toml` instead.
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

Python packages use a `pyproject.toml`. The pixi activation puts them on the `PYTHONPATH` (no installation), so
launch files start them with `python: <package>.<module>`.

## Tooling replacements

| ROS 2 | core stack |
|---|---|
| `rmw_zenohd` | `bb router` / `pixi run router` |
| `colcon build` / `colcon test` | `pixi run build` / `pixi run test` |
| `ROS_DOMAIN_ID`, `scripts/ros_bind_robot.sh` | `BB_DOMAIN_ID`, `source scripts/bind_robot.sh <robot>` |
| `ros2 topic list/echo/pub/hz/bw/info` | `bb topic list/echo/pub/hz/bw/info`, plus `bb topic latency` |
| `ros2 node`, `ros2 service`, `ros2 param`, `ros2 interface` | `bb node`, `bb service`, `bb param`, `bb interface` |
| `ros2 launch` | `bb launch <package> <file>.launch.yaml name:=value` |
| `ros2 bag record/play/info` | `bb record/play/info` (MCAP, readable by Foxglove and Lichtblick) |
| RViz2 | `pixi run viz` (viser) |
| rqt (graph, plot, reconfigure, console, service caller) | `pixi run web` |

## Status

Ported (in this branch):

| Package | Language | Notes |
|---|---|---|
| `bitbots_core/*` | Rust, Python | runtime, CLI (`bb`), launch, blackboard server, web UI (`bb-web`) |
| `bitbots_msgs` | protobuf | interfaces of all packages (also the not yet ported ones) |
| `bitbots_misc/bitbots_bringup` | launch | `sim_motion.launch.yaml`; the other launch files follow with their packages |
| `bitbots_misc/bitbots_diagnostic` | Rust | diagnostic aggregator (replaces the ROS `diagnostic_aggregator`), analyzers unchanged |
| `bitbots_misc/bitbots_extrinsic_calibration` | Rust | |
| `bitbots_misc/bitbots_parameter_blackboard` | config | node replaced by `bitbots_blackboard_server` |
| `bitbots_misc/bitbots_robot_description` | Rust | robot state publisher (replaces `robot_state_publisher`) |
| `bitbots_misc/bitbots_teleop` | Python | keyboard teleop; the joystick node follows with the joystick driver |
| `bitbots_lowlevel/bitbots_livelybot` | Rust | hardware interface from `lib/livelybot_hardware_sdk`: motors, Yesense IMU, power board (see its README) |
| `bitbots_misc/bitbots_tts` | Python | `speak()` helper; the TTS node follows with the audio packages |
| `bitbots_misc/bitbots_utils` | Python | rotation helpers and performance timing; ROS parameter helpers replaced by `bitbots_core` |
| `bitbots_misc/bitbots_viz` | Python | 3D visualization (replaces RViz2) |
| `bitbots_motion/bitbots_animation_server` | Python | |
| `bitbots_motion/bitbots_hcm` | Python | the C++ node shell is ported to Python |
| `bitbots_motion/bitbots_rl_motion` | Python | |
| `bitbots_motion/bitbots_splines` | Python | the C++ splines follow with their users |
| `bitbots_navigation/bitbots_base_footprint` | Rust | replaces `lib/humanoid_base_footprint` |
| `bitbots_navigation/bitbots_localization` | Rust | includes `lib/particle_filter` |
| `bitbots_navigation/bitbots_odometry` | Rust | |
| `bitbots_navigation/bitbots_rust_nav` | Rust | unchanged (no ROS 2) |
| `bitbots_robot/piplus_animations`, `piplus_description` | data | |
| `bitbots_simulation/bitbots_mujoco_sim` | Python | |
| `bitbots_world_model/bitbots_robot_filter` | Python | |
| `lib/dynamic_stack_decider` | Python | ROS debug publishing and the rqt visualization removed (upstream needs the same change) |

To port (from `ros2-migration-basis`):

| Package | Language | Notes |
|---|---|---|
| `bitbots_behavior/bitbots_blackboard`, `bitbots_body_behavior` | Python | uses the DSD |
| `bitbots_misc/system_monitor` | Python | |
| `bitbots_misc/bitbots_education` | Python | |
| `bitbots_misc/bitbots_ipm` | Python | with `lib/ipm`, `lib/soccer_ipm` |
| `bitbots_misc/bitbots_player_state` | Python | |
| `bitbots_misc/bitbots_whistle_detector` | Python | audio |
| `bitbots_motion/bitbots_animation_rqt` | Python | an animation editor in `bb-web` or the visualization |
| `bitbots_motion/bitbots_emergency`, `bitbots_head_mover` | C++ | to Rust like `bitbots_localization` |
| `bitbots_navigation/bitbots_localization_handler`, `bitbots_path_planning` | Python | path planning uses `bitbots_rust_nav` |
| `bitbots_team_communication/*` | Python, C++ | UDP/protobuf code stays, only the node interfaces change |
| `bitbots_vision` | Python, C++ | |
| `bitbots_world_model/bitbots_ball_filter` | Python | |
| `lib/game_controller_hsl` | Python | UDP code stays, only the node interfaces change |
| `lib/audio_common` | C++ | audio |
| `lib/imu_tools` | C++ | IMU filters (not used by the Pi Plus, its Yesense IMU computes the orientation) |
| `lib/livelybot_hardware_sdk` | C++ | rest of the SDK: service tools (set zero, timeout, board update), OLED display |
| `lib/zed-ros2-*` | C++ | camera driver (ZED SDK), ported last |
| `lib/soccer_field_map_generator` | Python | tool to generate the field maps; only its packaging is ROS 2 |
| `lib/udp_bridge` | Python | possibly replaced by a zenoh router link between robot and PC |

Replaced or obsolete: `lib/bitbots_tf_buffer` (`bitbots_core::tf`), `lib/ros2_numpy` (`bitbots_core.geometry`),
`lib/soccer_vision_3d_rviz_markers` (soccer vision displays of `bitbots_viz`), `lib/domain_bridge` (zenoh routers
connect domains and robots), `lib/biped_interfaces` and `lib/soccer_interfaces` (protobuf in `bitbots_msgs`),
`lib/launch` (`bitbots_launch`), `lib/rot_conv_lib` and `lib/ros2_python_extension` (no users left).
