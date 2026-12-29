import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.world import compute_game_settings, generate_world_xml, parse_num_robots
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import evaluate_condition_expression
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Teamplayer arguments to expose (name, description)
# Empty string default means "not set" - will use teamplayer's default
# sim is always true for mujoco simulation
TEAMPLAYER_ARGS = [
    ("audio", "Whether the audio system should be started", "false"),
    ("behavior", "Whether the behavior control system should be started", ""),
    ("behavior_dsd_file", "The behavior dsd file that should be used", ""),
    ("game_controller", "Whether the Gamecontroller module should be started", ""),
    ("ipm", "Whether the inverse perspective mapping should be started", ""),
    (
        "localization",
        "Select particle-filter localization (particle), simulator-ground-truth localization (fake), "
        "or a static map frame (static)",
        "",
    ),
    ("motion", "Whether the motion control system should be started", ""),
    ("path_planning", "Whether the path planning should be started", ""),
    ("teamcom", "Whether the team communication system should be started", ""),
    (
        "vision",
        "Select camera-based vision (real), in-process MuJoCo segmentation 2D vision (segmentation), "
        "fake 3D perception from simulator ground truth (fake_3d), or disable vision (none)",
        "",
    ),
    (
        "fake_perception_fov_gated",
        "Gate fake 3D detections by the robot camera frustum instead of publishing omniscient ground truth",
        "",
    ),
    (
        "fake_perception_max_range",
        "Maximum range for fake 3D detections (zero disables the range limit)",
        "",
    ),
    (
        "fake_perception_noise_stddev",
        "Standard deviation of additive Gaussian XY noise on fake 3D detections",
        "",
    ),
    ("whistle_detector", "Whether the whistle detector should be started", "false"),
    ("world_model", "Whether the world model should be started", ""),
    ("monitoring", "Whether the system monitor and udp bridge should be started", ""),
    ("record", "Whether the ros bag recording should be started", ""),
    ("tts", "Whether to speak", ""),
]


VALID_VISION_MODES = ("real", "fake_3d", "segmentation", "none")


def generate_domain_bridge_config(
    robot_domain: int,
    output_dir: Path,
    *,
    camera_active: bool = True,
    bridge_ground_truth: bool = False,
    bridge_segmentation_vision: bool = False,
) -> Path:
    """Generate domain bridge config file for a single robot.

    Returns the config file path.
    """
    main_domain = int(os.getenv("ROS_DOMAIN_ID", "0"))
    output_dir.mkdir(parents=True, exist_ok=True)

    namespace = f"robot{robot_domain}"

    config = {
        "name": f"robot{robot_domain}_bridge",
        "from_domain": main_domain,
        "to_domain": robot_domain,
        "topics": {
            # Clock: main → robot domain
            "clock": {
                "type": "rosgraph_msgs/msg/Clock",
            },
            # Referee whistle: main → robot domain
            "whistle_detected": {
                "type": "builtin_interfaces/msg/Time",
            },
        },
    }

    # Global ground-truth world topics: main → robot domain
    if bridge_ground_truth:
        config["topics"]["ground_truth/ball"] = {
            "type": "geometry_msgs/msg/PoseStamped",
        }
        config["topics"]["ground_truth/robots"] = {
            "type": "geometry_msgs/msg/PoseArray",
        }

    # Sensor topics: main → robot domain (with remap to remove namespace)
    sensor_topics = [
        ("joint_states", "sensor_msgs/msg/JointState"),
        ("imu/data", "sensor_msgs/msg/Imu"),
        ("zed/zed_node/rgb/camera_info", "sensor_msgs/msg/CameraInfo"),
        ("ground_truth/pose", "geometry_msgs/msg/PoseStamped"),
    ]
    if camera_active:
        sensor_topics.append(("zed/zed_node/rgb/image_rect_color", "sensor_msgs/msg/Image"))
    if bridge_segmentation_vision:
        sensor_topics.extend(
            [
                ("balls_in_image", "soccer_vision_2d_msgs/msg/BallArray"),
                ("robots_in_image", "soccer_vision_2d_msgs/msg/RobotArray"),
                ("line_mask_in_image", "sensor_msgs/msg/Image"),
            ]
        )

    for topic_suffix, msg_type in sensor_topics:
        src_topic = f"{namespace}/{topic_suffix}"
        config["topics"][src_topic] = {
            "type": msg_type,
            "remap": topic_suffix,
        }

    # Command topic: robot domain → main (reversed direction)
    # Key is source topic in from_domain, remap is destination in to_domain
    config["topics"]["joint_command"] = {
        "type": "bitbots_msgs/msg/JointCommand",
        "from_domain": robot_domain,
        "to_domain": main_domain,
        "remap": f"{namespace}/joint_command",
    }

    config_path = output_dir / f"robot{robot_domain}_bridge.yaml"
    with open(config_path, "w") as f:
        yaml.dump(config, f, default_flow_style=False, sort_keys=False)

    return config_path


def get_flag(context, name: str) -> bool | None:
    """Evaluate a boolean launch argument like the conditions in XML launch files do.

    Returns None if the argument is empty (not set) and raises if it is not a valid boolean.
    """
    argument = LaunchConfiguration(name)
    if not argument.perform(context):
        return None
    return evaluate_condition_expression(context, [argument])


def launch_setup(context):
    """Dynamically set up launches based on num_robots."""
    num_robots_spec = LaunchConfiguration("num_robots").perform(context)
    teams = parse_num_robots(num_robots_spec)
    num_robots = sum(teams)  # total robots across all teams
    robot_type = str(LaunchConfiguration("robot_type").perform(context))
    field_name = LaunchConfiguration("fieldname").perform(context)
    use_web = bool(get_flag(context, "web"))
    use_autoref = bool(get_flag(context, "autoref"))
    autoref_auto_start = bool(get_flag(context, "autoref_auto_start"))
    autoref_auto_start_delay = float(LaunchConfiguration("autoref_auto_start_delay").perform(context))
    autoref_auto_switch_half = bool(get_flag(context, "autoref_auto_switch_half"))
    autoref_wait_for_robots = bool(get_flag(context, "autoref_wait_for_robots"))
    autoref_competition = LaunchConfiguration("autoref_competition").perform(context)
    sim_log_level = LaunchConfiguration("sim_log_level").perform(context)
    start_teamplayer = bool(get_flag(context, "teamplayer"))
    segmentation_scale = float(LaunchConfiguration("segmentation_scale").perform(context))
    package_share = get_package_share_directory("bitbots_mujoco_sim")
    bridge_config_dir = Path(package_share) / "config" / "domain_bridges"

    # An unset vision argument falls back to the teamplayer default ("real")
    vision_mode = (LaunchConfiguration("vision").perform(context) or "real").strip().lower()
    if vision_mode not in VALID_VISION_MODES:
        raise ValueError(f"Invalid vision mode '{vision_mode}'. Expected one of: {', '.join(VALID_VISION_MODES)}")

    camera_active = vision_mode == "real"
    segmentation_vision = vision_mode == "segmentation"
    bridge_ground_truth = vision_mode == "fake_3d"

    # Get teamplayer argument values - only pass if explicitly set (not empty)
    teamplayer_args = ["sim:=true", f"fieldname:={field_name}"]  # sim is always true for mujoco simulation
    for arg_name, _, _ in TEAMPLAYER_ARGS:
        value = LaunchConfiguration(arg_name).perform(context)
        if value:  # Only pass if not empty string
            teamplayer_args.append(f"{arg_name}:={value}")

    world_file = generate_world_xml(
        teams,
        package_share,
        robot_type,
        field_name=field_name,
    )

    # Compute individual game settings for every robot so that each robot gets its
    # own team affiliation, bot id and role instead of relying on hand-written
    # per-domain config files. Ordered the same as the robot domains below.
    game_settings = compute_game_settings(teams)

    actions = []

    localization_mode = LaunchConfiguration("localization").perform(context).strip().lower()
    if vision_mode == "fake_3d" and localization_mode in ("", "particle"):
        actions.append(
            LogInfo(
                msg=(
                    "WARNING: vision:=fake_3d does not publish field line detections required by "
                    "particle-filter localization; pass localization:=fake unless testing localization without lines."
                )
            )
        )

    sim_env = {}
    if use_web and (camera_active or segmentation_vision) and "MUJOCO_GL" not in os.environ:
        # The web viewer runs headless, so MuJoCo needs EGL instead of GLFW for camera/segmentation rendering
        sim_env["MUJOCO_GL"] = "egl"

    actions.append(
        LogInfo(
            msg=(
                f"Starting MuJoCo simulation with {num_robots} robot(s) "
                f"(vision={vision_mode}, camera_active={camera_active}, "
                f"segmentation_vision={segmentation_vision})"
            )
        ),
    )
    actions.append(
        Node(
            package="bitbots_mujoco_sim",
            executable="sim",
            name="sim_interface",
            output="screen",
            emulate_tty=True,
            additional_env=sim_env,
            arguments=["--ros-args", "--log-level", f"sim_interface:={sim_log_level}"],
            parameters=[
                {
                    "world_file": str(world_file),
                    "web": use_web,
                    "camera_active": camera_active,
                    "segmentation_vision": segmentation_vision,
                    "segmentation_scale": segmentation_scale,
                    "fieldname": field_name,
                    "num_robots": num_robots_spec,
                    "autoref": use_autoref,
                    "autoref_auto_start": autoref_auto_start,
                    "autoref_auto_start_delay": autoref_auto_start_delay,
                    "autoref_auto_switch_half": autoref_auto_switch_half,
                    "autoref_wait_for_robots": autoref_wait_for_robots,
                    "autoref_competition": autoref_competition,
                }
            ],
        ),
    )

    # 11 is the standard starting id for our robots
    for robot_index, robot_domain in enumerate(range(11, num_robots + 11)):
        config_file = generate_domain_bridge_config(
            robot_domain,
            bridge_config_dir,
            camera_active=camera_active,
            bridge_ground_truth=bridge_ground_truth,
            bridge_segmentation_vision=segmentation_vision,
        )
        actions.append(
            LogInfo(msg=f"Starting domain bridge for robot{robot_domain} (domain {robot_domain})"),
        )
        actions.append(
            Node(
                package="domain_bridge",
                executable="domain_bridge",
                name=f"domain_bridge_robot{robot_domain}",
                arguments=[str(config_file)],
                output="screen",
                emulate_tty=True,
            ),
        )

        # Pass this robot's individual game settings down to the teamplayer stack,
        # where parameter_blackboard.launch.py applies them on top of the shared
        # game_settings.yaml defaults.
        robot_game_settings_args = [f"{key}:={value}" for key, value in game_settings[robot_index].items()]

        if start_teamplayer:
            actions.append(
                TimerAction(
                    period=3.0 * (robot_index + 1),  # start the first after 3, the second after 6, etc.
                    actions=[
                        LogInfo(msg=f"Launching teamplayer stack for robot{robot_domain} in domain {robot_domain}"),
                        ExecuteProcess(
                            cmd=[
                                "ros2",
                                "launch",
                                "bitbots_bringup",
                                "teamplayer.launch",
                            ]
                            + teamplayer_args
                            + robot_game_settings_args,
                            output="screen",
                            additional_env={"ROS_DOMAIN_ID": str(robot_domain)},
                        ),
                    ],
                )
            )
        else:
            args = " ".join(teamplayer_args + robot_game_settings_args)
            actions.append(LogInfo(msg=f"Will not start teamplayer stack for robot{robot_domain}"))
            actions.append(
                LogInfo(
                    msg=f"ROS_DOMAIN_ID={robot_domain} pixi run ros2 launch bitbots_bringup teamplayer.launch {args}"
                )
            )

    return actions


def generate_launch_description():
    """Launch MuJoCo simulation with domain bridge for multi-robot support."""

    declared_args = [
        DeclareLaunchArgument(
            "teamplayer",
            default_value="true",
            description="Whether to launch the teamplayer software stack for the simulated robots",
        ),
        DeclareLaunchArgument(
            "num_robots",
            default_value="1",
            description=(
                "Robot setup in the simulation. Either a single number for one team "
                "(e.g. '3') or a colon separated team setup (e.g. '2:2' for a 2 vs 2)."
            ),
        ),
        DeclareLaunchArgument(
            "robot_type",
            default_value="piplus",
            description="Set the type of robot used (piplus, x02)",
        ),
        DeclareLaunchArgument(
            "fieldname",
            default_value="hsl_kid",
            description="Field configuration to use for the simulation",
        ),
        DeclareLaunchArgument(
            "web",
            default_value="true",
            description="Use web-based mjviser viewer instead of the native MuJoCo viewer",
        ),
        DeclareLaunchArgument(
            "segmentation_scale",
            default_value="0.5",
            description="Resolution scale factor in (0, 1] for MuJoCo segmentation rendering when vision:=segmentation",
        ),
        DeclareLaunchArgument(
            "autoref",
            default_value="true",
            description="Run the automatic referee inside the simulation",
        ),
        DeclareLaunchArgument(
            "autoref_auto_start",
            default_value="true",
            description="Automatically start kick-off after walk-in completes (set false for manual GUI/service start)",
        ),
        DeclareLaunchArgument(
            "autoref_auto_start_delay",
            default_value="0.0",
            description="Sim-time delay in seconds after walk-in completion before auto-starting kick-off",
        ),
        DeclareLaunchArgument(
            "autoref_auto_switch_half",
            default_value="false",
            description="Automatically switch to the second half when the first half finishes",
        ),
        DeclareLaunchArgument(
            "autoref_wait_for_robots",
            default_value="true",
            description="Wait for all robots to respond to GameController packets before switching to Ready",
        ),
        DeclareLaunchArgument(
            "autoref_competition",
            default_value="small_advanced",
            description="GameController competition parameter preset from game_controller_vendor",
        ),
        DeclareLaunchArgument(
            "sim_log_level",
            default_value="info",
            description="ROS log level for the sim_interface node (e.g. debug, info, warn)",
        ),
    ]

    # Add all teamplayer arguments (empty default means use teamplayer's default)
    for arg_name, description, default_value in TEAMPLAYER_ARGS:
        declared_args.append(
            DeclareLaunchArgument(
                arg_name,
                default_value=default_value,
                description=description,
            )
        )

    return LaunchDescription(
        declared_args
        + [
            # All setup happens in OpaqueFunction to ensure proper ordering
            OpaqueFunction(function=launch_setup),
        ]
    )
