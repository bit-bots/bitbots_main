import os
import resource
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.world import (
    KINEMATIC_CAPSULE_MODEL,
    compute_game_settings,
    generate_world_xml,
    parse_num_robots,
)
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
    (
        "motion",
        "Select full motion stack (real), in-process kinematic motion faker with folded-in head control (fake), "
        "or disable motion (none)",
        "",
    ),
    ("path_planning", "Whether the path planning should be started", ""),
    ("teamcom", "Whether the team communication system should be started", ""),
    (
        "vision",
        "Select camera-based vision (real), in-process MuJoCo segmentation 2D vision (segmentation), "
        "in-process fake 3D perception from simulator ground truth (fake_3d), or disable vision (none)",
        "",
    ),
    ("whistle_detector", "Whether the whistle detector should be started", "false"),
    ("world_model", "Whether the world model should be started", ""),
    ("monitoring", "Whether the system monitor and udp bridge should be started", ""),
    ("record", "Whether the ros bag recording should be started", ""),
    ("tts", "Whether to speak", ""),
]


VALID_VISION_MODES = ("real", "fake_3d", "segmentation", "none")
VALID_MOTION_MODES = ("real", "fake", "none")
VALID_SIMULATORS = ("mujoco", "2d")
VALID_KINEMATIC_MODELS = ("auto", "capsule", "piplus", "piplus_simple")
VALID_DOMAIN_BRIDGES = ("ros", "zenoh")

# Default thread-pool limits for simulation child processes. Without these,
# every Python/C++ node that imports numpy, OpenCV, or OpenMP spawns a
# full-core thread pool of idle or spin-waiting threads, causing heavy
# scheduler contention in multi-robot simulations. Any variable already set in
# the caller's environment is preserved so explicit user overrides win.
SINGLE_THREAD_POOL_ENV = {
    "OPENBLAS_NUM_THREADS": "1",
    "OMP_NUM_THREADS": "1",
    "MKL_NUM_THREADS": "1",
    "NUMEXPR_NUM_THREADS": "1",
}


def build_simulation_process_env(
    *,
    base_env: dict[str, str] | None = None,
) -> dict[str, str]:
    """Return additional environment variables that curb per-process thread pools.

    Variables already present in ``base_env`` (defaults to ``os.environ``) are
    left untouched so explicit user overrides always win.
    """
    existing = os.environ if base_env is None else base_env
    return {key: value for key, value in SINGLE_THREAD_POOL_ENV.items() if key not in existing}


def clamp_shm_alloc_size(requested_bytes: int, memlock_soft_limit: int | None = None) -> int:
    """Clamp Zenoh POSIX SHM pool size to fit safely within RLIMIT_MEMLOCK."""
    if memlock_soft_limit is None:
        memlock_soft_limit = resource.getrlimit(resource.RLIMIT_MEMLOCK)[0]
    if memlock_soft_limit == resource.RLIM_INFINITY or memlock_soft_limit <= 0:
        return requested_bytes
    # Leave half the memlock budget free for Zenoh metadata and other mappings.
    safe_cap = max(65536, memlock_soft_limit // 2)
    return min(requested_bytes, safe_cap)


def build_zenoh_shm_env(
    alloc_bytes: int,
    *,
    message_size_threshold: int = 65536,
    base_env: dict[str, str] | None = None,
    memlock_soft_limit: int | None = None,
) -> dict[str, str]:
    """Return environment overrides enabling Zenoh SHM for large payloads."""
    existing = os.environ if base_env is None else base_env
    extra: dict[str, str] = {}
    if "ZENOH_CONFIG_OVERRIDE" not in existing:
        extra["ZENOH_CONFIG_OVERRIDE"] = "transport/shared_memory/enabled=true"
    elif "shared_memory" not in existing["ZENOH_CONFIG_OVERRIDE"]:
        prev = existing["ZENOH_CONFIG_OVERRIDE"].rstrip(";")
        extra["ZENOH_CONFIG_OVERRIDE"] = (
            f"{prev};transport/shared_memory/enabled=true" if prev else "transport/shared_memory/enabled=true"
        )
    if "ZENOH_SHM_MESSAGE_SIZE_THRESHOLD" not in existing:
        extra["ZENOH_SHM_MESSAGE_SIZE_THRESHOLD"] = str(message_size_threshold)
    if "ZENOH_SHM_ALLOC_SIZE" not in existing:
        extra["ZENOH_SHM_ALLOC_SIZE"] = str(clamp_shm_alloc_size(alloc_bytes, memlock_soft_limit))
    return extra


def generate_domain_bridge_config(
    robot_domain: int,
    output_dir: Path,
    *,
    camera_active: bool = True,
    bridge_segmentation_vision: bool = False,
    kinematic_motion: bool = False,
    fake_motion: bool = False,
    fake_perception: bool = False,
    fake_localization: bool = False,
    use_autoref: bool = True,
) -> Path:
    """Generate domain bridge config file for a single robot (ROS domain_bridge backend).

    Returns the config file path.
    """
    if fake_motion:
        raise ValueError(
            "domain_bridge:=ros cannot bridge in-process fake_motion ROS 2 action servers "
            "(rl_kick, animation, look_at_goal); use domain_bridge:=zenoh."
        )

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

    if fake_localization:
        config["topics"]["field/map"] = {
            "type": "nav_msgs/msg/OccupancyGrid",
        }

    # Sensor and in-process faker outputs: main → robot domain (with remap to remove namespace)
    sensor_topics: list[tuple[str, str]] = [
        ("zed/zed_node/rgb/camera_info", "sensor_msgs/msg/CameraInfo"),
    ]
    if not kinematic_motion:
        sensor_topics.extend(
            [
                ("joint_states", "sensor_msgs/msg/JointState"),
                ("imu/data", "sensor_msgs/msg/Imu"),
            ]
        )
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
    if fake_perception:
        sensor_topics.extend(
            [
                ("balls_relative", "soccer_vision_3d_msgs/msg/BallArray"),
                ("robots_relative", "soccer_vision_3d_msgs/msg/RobotArray"),
            ]
        )
    if fake_localization:
        sensor_topics.extend(
            [
                ("pose_with_covariance", "geometry_msgs/msg/PoseWithCovarianceStamped"),
                ("tf", "tf2_msgs/msg/TFMessage"),
            ]
        )

    for topic_suffix, msg_type in sensor_topics:
        src_topic = f"{namespace}/{topic_suffix}"
        config["topics"][src_topic] = {
            "type": msg_type,
            "remap": topic_suffix,
        }

    # Command and feedback topics: robot domain → main (reversed direction)
    reverse_topics: list[tuple[str, str]] = []
    if not kinematic_motion:
        reverse_topics.append(("joint_command", "bitbots_msgs/msg/JointCommand"))
    if fake_localization:
        reverse_topics.append(("motion_odometry", "nav_msgs/msg/Odometry"))
        if not use_autoref:
            reverse_topics.append(("gamestate", "game_controller_hsl_interfaces/msg/GameState"))

    for topic_suffix, msg_type in reverse_topics:
        config["topics"][topic_suffix] = {
            "type": msg_type,
            "from_domain": robot_domain,
            "to_domain": main_domain,
            "remap": f"{namespace}/{topic_suffix}",
        }

    config_path = output_dir / f"robot{robot_domain}_bridge.yaml"
    with open(config_path, "w") as f:
        yaml.dump(config, f, default_flow_style=False, sort_keys=False)

    return config_path


def generate_zenoh_bridge_config(
    robot_domains: list[int],
    output_dir: Path,
    *,
    camera_active: bool = True,
    bridge_segmentation_vision: bool = False,
    kinematic_motion: bool = False,
    fake_motion: bool = False,
    fake_perception: bool = False,
    fake_localization: bool = False,
    use_autoref: bool = True,
    shm: bool = False,
) -> Path:
    """Generate a single Zenoh-level domain bridge config covering all robots."""
    main_domain = int(os.getenv("ROS_DOMAIN_ID", "0"))
    output_dir.mkdir(parents=True, exist_ok=True)

    rules: list[dict] = [
        # Fan-out global topics: main -> all robot domains
        {"from_domain": main_domain, "to_domains": robot_domains, "from_topic": "/clock", "to_topic": "/clock"},
        {
            "from_domain": main_domain,
            "to_domains": robot_domains,
            "from_topic": "/whistle_detected",
            "to_topic": "/whistle_detected",
        },
    ]
    if fake_localization:
        rules.append(
            {
                "from_domain": main_domain,
                "to_domains": robot_domains,
                "from_topic": "/field/map",
                "to_topic": "/field/map",
            }
        )

    sim_to_robot: list[str] = [
        "zed/zed_node/rgb/camera_info",
    ]
    if not kinematic_motion:
        sim_to_robot.extend(["joint_states", "imu/data"])
    if camera_active:
        sim_to_robot.append("zed/zed_node/rgb/image_rect_color")
    if bridge_segmentation_vision:
        sim_to_robot.extend(["balls_in_image", "robots_in_image", "line_mask_in_image"])
    if fake_perception:
        sim_to_robot.extend(["balls_relative", "robots_relative"])
    if fake_localization:
        sim_to_robot.append("pose_with_covariance")
    if fake_motion:
        sim_to_robot.extend(["robot_state", "imu/data", "tf_static"])
    if fake_motion or fake_localization:
        sim_to_robot.append("tf")
    # Preserve order while deduplicating (e.g. imu/data if both paths ever overlap)
    sim_to_robot = list(dict.fromkeys(sim_to_robot))

    sim_to_robot_actions: list[str] = (
        ["rl_kick/_action/*", "animation/_action/*", "look_at_goal/_action/*"] if fake_motion else []
    )

    robot_to_sim: list[str] = []
    if fake_motion:
        robot_to_sim.extend(["cmd_vel", "head_mode", "hcm_deactivate", "kick", "ball_position_relative_filtered"])
    elif not kinematic_motion:
        robot_to_sim.append("joint_command")
    if fake_localization and not fake_motion:
        robot_to_sim.append("motion_odometry")
    if fake_localization and not use_autoref:
        robot_to_sim.append("gamestate")

    for robot_domain in robot_domains:
        ns = f"robot{robot_domain}"
        for topic_suffix in sim_to_robot:
            rules.append(
                {
                    "from_domain": main_domain,
                    "to_domains": [robot_domain],
                    "from_topic": f"/{ns}/{topic_suffix}",
                    "to_topic": f"/{topic_suffix}",
                }
            )
        for action_pattern in sim_to_robot_actions:
            rules.append(
                {
                    "from_domain": main_domain,
                    "to_domains": [robot_domain],
                    "from_topic": f"/{ns}/{action_pattern}",
                    "to_topic": f"/{action_pattern}",
                }
            )
        for topic_suffix in robot_to_sim:
            rules.append(
                {
                    "from_domain": robot_domain,
                    "to_domains": [main_domain],
                    "from_topic": f"/{topic_suffix}",
                    "to_topic": f"/{ns}/{topic_suffix}",
                }
            )

    config = {
        "node_name": "zenoh_domain_bridge",
        "shm": shm,
        "rules": rules,
    }
    config_path = output_dir / "zenoh_domain_bridge.yaml"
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
    use_headless = bool(get_flag(context, "headless"))
    use_autoref = bool(get_flag(context, "autoref"))
    autoref_auto_start = bool(get_flag(context, "autoref_auto_start"))
    autoref_auto_start_delay = float(LaunchConfiguration("autoref_auto_start_delay").perform(context))
    autoref_auto_switch_half = bool(get_flag(context, "autoref_auto_switch_half"))
    autoref_wait_for_robots = bool(get_flag(context, "autoref_wait_for_robots"))
    autoref_competition = LaunchConfiguration("autoref_competition").perform(context)
    sim_log_level = LaunchConfiguration("sim_log_level").perform(context)
    start_teamplayer = bool(get_flag(context, "teamplayer"))
    segmentation_scale = float(LaunchConfiguration("segmentation_scale").perform(context))
    simulator_backend = LaunchConfiguration("simulator").perform(context).strip().lower()
    if simulator_backend not in VALID_SIMULATORS:
        raise ValueError(
            f"Invalid simulator backend '{simulator_backend}'. Expected one of: {', '.join(VALID_SIMULATORS)}"
        )

    kinematic_model = LaunchConfiguration("kinematic_robot_model").perform(context).strip().lower()
    if kinematic_model not in VALID_KINEMATIC_MODELS:
        raise ValueError(
            f"Invalid kinematic_robot_model '{kinematic_model}'. Expected one of: {', '.join(VALID_KINEMATIC_MODELS)}"
        )

    domain_bridge_backend = LaunchConfiguration("domain_bridge").perform(context).strip().lower()
    if domain_bridge_backend not in VALID_DOMAIN_BRIDGES:
        raise ValueError(
            f"Invalid domain_bridge '{domain_bridge_backend}'. Expected one of: {', '.join(VALID_DOMAIN_BRIDGES)}"
        )

    use_zenoh_shm = bool(get_flag(context, "zenoh_shm"))

    real_time_factor = float(LaunchConfiguration("real_time_factor").perform(context))
    launch_rviz = bool(get_flag(context, "rviz"))
    record_sim = bool(get_flag(context, "record_sim"))
    record_sim_output = LaunchConfiguration("record_sim_output").perform(context).strip()
    publish_markers = bool(get_flag(context, "publish_markers")) or (
        simulator_backend == "2d" and (launch_rviz or record_sim)
    )

    package_share = get_package_share_directory("bitbots_mujoco_sim")
    bridge_config_dir = Path(package_share) / "config" / "domain_bridges"

    raw_vision = LaunchConfiguration("vision").perform(context).strip().lower()
    raw_motion = LaunchConfiguration("motion").perform(context).strip().lower()
    raw_localization = LaunchConfiguration("localization").perform(context).strip().lower()

    if simulator_backend == "2d":
        # Pure-Python 2D backend has no camera renderer or articulated physics.
        vision_mode = raw_vision or "fake_3d"
        motion_mode = raw_motion or "fake"
        localization_mode = raw_localization or "fake"
        if vision_mode not in ("fake_3d", "none"):
            raise ValueError(
                f"simulator:=2d does not support vision:={vision_mode}; use vision:=fake_3d or vision:=none."
            )
        if motion_mode not in ("fake", "none"):
            raise ValueError(f"simulator:=2d does not support motion:={motion_mode}; use motion:=fake or motion:=none.")
    else:
        vision_mode = raw_vision or "real"
        motion_mode = raw_motion or "real"
        localization_mode = raw_localization

    if vision_mode not in VALID_VISION_MODES:
        raise ValueError(f"Invalid vision mode '{vision_mode}'. Expected one of: {', '.join(VALID_VISION_MODES)}")
    if motion_mode not in VALID_MOTION_MODES:
        raise ValueError(f"Invalid motion mode '{motion_mode}'. Expected one of: {', '.join(VALID_MOTION_MODES)}")

    camera_active = vision_mode == "real"
    segmentation_vision = vision_mode == "segmentation"
    fake_perception = vision_mode == "fake_3d"
    fake_motion = motion_mode == "fake"
    fake_localization = localization_mode == "fake"
    kinematic_motion = fake_motion or simulator_backend == "2d"
    shm_active = use_zenoh_shm and (camera_active or segmentation_vision)

    fake_motion_odom_drift = float(LaunchConfiguration("fake_motion_odom_drift").perform(context))
    fake_motion_kick_speed_noise = float(LaunchConfiguration("fake_motion_kick_speed_noise").perform(context))
    fake_motion_kick_angle_noise = float(LaunchConfiguration("fake_motion_kick_angle_noise").perform(context))
    fake_perception_fov_gated = bool(get_flag(context, "fake_perception_fov_gated"))
    fake_perception_max_range = float(LaunchConfiguration("fake_perception_max_range").perform(context))
    fake_perception_noise_stddev = float(LaunchConfiguration("fake_perception_noise_stddev").perform(context))

    faker_node_params = {
        "fake_motion": fake_motion,
        "fake_motion_odom_drift": fake_motion_odom_drift,
        "fake_motion_kick_speed_noise": fake_motion_kick_speed_noise,
        "fake_motion_kick_angle_noise": fake_motion_kick_angle_noise,
        "fake_perception": fake_perception,
        "fake_perception_fov_gated": fake_perception_fov_gated,
        "fake_perception_max_range": fake_perception_max_range,
        "fake_perception_noise_stddev": fake_perception_noise_stddev,
        "fake_localization": fake_localization,
    }

    # Get teamplayer argument values - only pass if explicitly set (not empty) or defaulted for 2D sim
    teamplayer_overrides = {
        "vision": vision_mode if (raw_vision or simulator_backend == "2d") else "",
        "motion": motion_mode if (raw_motion or simulator_backend == "2d") else "",
        "localization": localization_mode if (raw_localization or simulator_backend == "2d") else "",
    }
    teamplayer_args = ["sim:=true", f"fieldname:={field_name}"]  # sim is always true for simulation
    for arg_name, _, _ in TEAMPLAYER_ARGS:
        value = teamplayer_overrides.get(arg_name, LaunchConfiguration(arg_name).perform(context))
        if value:  # Only pass if not empty string
            teamplayer_args.append(f"{arg_name}:={value}")

    # Compute individual game settings for every robot so that each robot gets its
    # own team affiliation, bot id and role instead of relying on hand-written
    # per-domain config files. Ordered the same as the robot domains below.
    game_settings = compute_game_settings(teams)

    actions = []

    if vision_mode == "fake_3d" and localization_mode in ("", "particle"):
        actions.append(
            LogInfo(
                msg=(
                    "WARNING: vision:=fake_3d does not publish field line detections required by "
                    "particle-filter localization; pass localization:=fake unless testing localization without lines."
                )
            )
        )

    if simulator_backend == "2d":
        actions.append(
            LogInfo(
                msg=(
                    f"Starting pure-Python 2D simulation with {num_robots} robot(s) "
                    f"(vision={vision_mode}, motion={motion_mode}, rtf={real_time_factor})"
                )
            ),
        )
        actions.append(
            Node(
                package="bitbots_2d_sim",
                executable="sim_2d",
                name="sim_interface",
                output="screen",
                emulate_tty=True,
                additional_env=build_simulation_process_env(),
                arguments=["--ros-args", "--log-level", f"sim_interface:={sim_log_level}"],
                parameters=[
                    {
                        "num_robots": str(num_robots_spec),
                        "fieldname": field_name,
                        "use_namespace": True,
                        "real_time_factor": real_time_factor,
                        "publish_markers": publish_markers,
                        "autoref": use_autoref,
                        "autoref_auto_start": autoref_auto_start,
                        "autoref_auto_start_delay": autoref_auto_start_delay,
                        "autoref_auto_switch_half": autoref_auto_switch_half,
                        "autoref_wait_for_robots": autoref_wait_for_robots,
                        "autoref_competition": autoref_competition,
                        **faker_node_params,
                    }
                ],
            ),
        )
        if launch_rviz:
            rviz_cfg = Path(get_package_share_directory("bitbots_2d_sim")) / "config" / "sim_2d.rviz"
            actions.append(
                Node(
                    package="rviz2",
                    executable="rviz2",
                    name="sim_2d_rviz",
                    output="screen",
                    arguments=["-d", str(rviz_cfg)],
                    parameters=[{"use_sim_time": True}],
                ),
            )
        if record_sim:
            rec_cmd = ["ros2", "bag", "record", "-s", "mcap", "--use-sim-time"]
            if record_sim_output:
                rec_cmd.extend(["-o", record_sim_output])
            rec_cmd.extend(
                ["/clock", "/sim_2d/field_markers", "/sim_2d/markers", "/ground_truth/ball", "/ground_truth/robots"]
            )
            actions.append(ExecuteProcess(cmd=rec_cmd, output="screen"))
    else:
        use_capsule = kinematic_motion and (
            kinematic_model == "capsule" or (kinematic_model == "auto" and not (camera_active or segmentation_vision))
        )
        if use_capsule:
            resolved_robot_type = KINEMATIC_CAPSULE_MODEL
            resolved_kin_model = "capsule"
        elif kinematic_motion and kinematic_model != "auto":
            resolved_robot_type = kinematic_model
            resolved_kin_model = kinematic_model
        else:
            resolved_robot_type = robot_type
            resolved_kin_model = robot_type

        world_file = generate_world_xml(
            teams,
            package_share,
            resolved_robot_type,
            field_name=field_name,
        )

        sim_env = build_simulation_process_env()
        if shm_active:
            sim_env.update(build_zenoh_shm_env(64 * 1024 * 1024))
        if (use_web or use_headless) and (camera_active or segmentation_vision) and "MUJOCO_GL" not in os.environ:
            # Headless and web modes have no X server, so MuJoCo needs EGL instead of GLFW for rendering
            sim_env["MUJOCO_GL"] = "egl"

        actions.append(
            LogInfo(
                msg=(
                    f"Starting MuJoCo simulation with {num_robots} robot(s) "
                    f"(vision={vision_mode}, motion={motion_mode}, model={resolved_robot_type}, "
                    f"camera_active={camera_active}, segmentation_vision={segmentation_vision})"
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
                        "headless": use_headless,
                        "real_time_factor": real_time_factor,
                        "camera_active": camera_active,
                        "segmentation_vision": segmentation_vision,
                        "segmentation_scale": segmentation_scale,
                        "kinematic_motion": kinematic_motion,
                        "kinematic_robot_model": resolved_kin_model,
                        "robot_type": resolved_robot_type,
                        "fieldname": field_name,
                        "num_robots": num_robots_spec,
                        "autoref": use_autoref,
                        "autoref_auto_start": autoref_auto_start,
                        "autoref_auto_start_delay": autoref_auto_start_delay,
                        "autoref_auto_switch_half": autoref_auto_switch_half,
                        "autoref_wait_for_robots": autoref_wait_for_robots,
                        "autoref_competition": autoref_competition,
                        **faker_node_params,
                    }
                ],
            ),
        )

    # 11 is the standard starting id for our robots
    robot_domains = list(range(11, num_robots + 11))

    if domain_bridge_backend == "zenoh":
        zenoh_cfg = generate_zenoh_bridge_config(
            robot_domains,
            bridge_config_dir,
            camera_active=camera_active,
            bridge_segmentation_vision=segmentation_vision,
            kinematic_motion=kinematic_motion,
            fake_motion=fake_motion,
            fake_perception=fake_perception,
            fake_localization=fake_localization,
            use_autoref=use_autoref,
            shm=shm_active,
        )
        actions.append(
            LogInfo(msg=f"Starting single Zenoh domain bridge for {num_robots} robot(s) ({zenoh_cfg})"),
        )
        actions.append(
            Node(
                package="bitbots_zenoh_domain_bridge",
                executable="zenoh_domain_bridge",
                name="zenoh_domain_bridge",
                arguments=[str(zenoh_cfg)],
                output="screen",
                emulate_tty=True,
            ),
        )

    for robot_index, robot_domain in enumerate(robot_domains):
        if domain_bridge_backend == "ros":
            config_file = generate_domain_bridge_config(
                robot_domain,
                bridge_config_dir,
                camera_active=camera_active,
                bridge_segmentation_vision=segmentation_vision,
                kinematic_motion=kinematic_motion,
                fake_motion=fake_motion,
                fake_perception=fake_perception,
                fake_localization=fake_localization,
                use_autoref=use_autoref,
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
            teamplayer_env = build_simulation_process_env()
            teamplayer_env["ROS_DOMAIN_ID"] = str(robot_domain)
            if shm_active:
                teamplayer_env["BITBOTS_ZENOH_SHM"] = "1"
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
                            additional_env=teamplayer_env,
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
            description="Set the type of robot used (piplus, piplus_simple, x02)",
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
            "headless",
            default_value="false",
            description="Run MuJoCo headless without any viewer (no mjviser, no GLFW)",
        ),
        DeclareLaunchArgument(
            "segmentation_scale",
            default_value="0.5",
            description="Resolution scale factor in (0, 1] for MuJoCo segmentation rendering when vision:=segmentation",
        ),
        DeclareLaunchArgument(
            "simulator",
            default_value="mujoco",
            description="Select simulator backend: mujoco (3D MuJoCo) or 2d (pure-Python 2D kinematic simulator)",
        ),
        DeclareLaunchArgument(
            "domain_bridge",
            default_value="zenoh",
            description="Select domain bridge backend: zenoh (single Rust Zenoh-level bridge, supports actions) or ros (per-robot ROS domain_bridge, topics only)",
        ),
        DeclareLaunchArgument(
            "zenoh_shm",
            default_value="false",
            description="Enable Zenoh shared-memory transport for image topics across sim_interface, zenoh_domain_bridge, vision, and IPM",
        ),
        DeclareLaunchArgument(
            "fake_motion_odom_drift",
            default_value="0.0",
            description="Random-walk odometry drift standard deviation when motion:=fake",
        ),
        DeclareLaunchArgument(
            "fake_motion_kick_speed_noise",
            default_value="0.83",
            description="Gaussian kick speed noise standard deviation when motion:=fake",
        ),
        DeclareLaunchArgument(
            "fake_motion_kick_angle_noise",
            default_value="0.118",
            description="Gaussian kick heading noise standard deviation when motion:=fake",
        ),
        DeclareLaunchArgument(
            "fake_perception_fov_gated",
            default_value="true",
            description="Gate fake 3D detections by the robot camera frustum instead of publishing omniscient ground truth",
        ),
        DeclareLaunchArgument(
            "fake_perception_max_range",
            default_value="0.0",
            description="Maximum range for fake 3D detections (zero disables the range limit)",
        ),
        DeclareLaunchArgument(
            "fake_perception_noise_stddev",
            default_value="0.0",
            description="Standard deviation of additive Gaussian XY noise on fake 3D detections",
        ),
        DeclareLaunchArgument(
            "kinematic_robot_model",
            default_value="auto",
            description="Robot model in MuJoCo kinematic mode: auto (capsule for fake_3d/none, robot_type for real/segmentation), capsule, piplus, or piplus_simple",
        ),
        DeclareLaunchArgument(
            "real_time_factor",
            default_value="1.0",
            description="Target real-time factor for simulator:=2d or headless MuJoCo (zero or negative runs uncapped)",
        ),
        DeclareLaunchArgument(
            "publish_markers",
            default_value="false",
            description="Publish RViz2 MarkerArray visualization on /sim_2d/field_markers and /sim_2d/markers when simulator:=2d",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz2 with the bitbots_2d_sim view when simulator:=2d (auto-enables publish_markers)",
        ),
        DeclareLaunchArgument(
            "record_sim",
            default_value="false",
            description="Record simulator:=2d markers and ground truth to an MCAP rosbag (auto-enables publish_markers)",
        ),
        DeclareLaunchArgument(
            "record_sim_output",
            default_value="",
            description="Optional output directory for record_sim MCAP bag (empty uses timestamped default)",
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
