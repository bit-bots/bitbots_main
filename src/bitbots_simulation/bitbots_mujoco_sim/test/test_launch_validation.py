from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import ExecuteLocal, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


def _perform(seq, context: LaunchContext) -> str:
    if isinstance(seq, str):
        return seq
    return "".join(part.perform(context) if hasattr(part, "perform") else str(part) for part in seq)


def _evaluate_launch(launch_file: Path, args: dict[str, str]) -> tuple[list[tuple[str, dict]], list[tuple[str, str]]]:
    context = LaunchContext()
    for key, value in args.items():
        context.launch_configurations[key] = value
    include = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(launch_file)),
        launch_arguments=list(args.items()),
    )
    entities = include.visit(context)
    nodes: list[tuple[str, dict]] = []
    envs: list[tuple[str, str]] = []

    def walk(items):
        for entity in items:
            if getattr(entity, "condition", None) is not None and not entity.condition.evaluate(context):
                continue
            if isinstance(entity, Node):
                params: dict = {}
                if entity._Node__parameters:
                    for entry in evaluate_parameters(context, entity._Node__parameters):
                        if isinstance(entry, dict):
                            params.update(entry)
                nodes.append((_perform(entity._Node__node_executable, context), params))
            elif isinstance(entity, SetEnvironmentVariable):
                envs.append((_perform(entity.name, context), _perform(entity.value, context)))
            elif isinstance(entity, ExecuteLocal):
                continue
            else:
                children = entity.visit(context)
                if children:
                    walk(children)

    walk(entities)
    return nodes, envs


def test_fake_perception_launch_forces_parameter_types():
    pkg_sim = Path(get_package_share_directory("bitbots_mujoco_sim"))

    nodes, _ = _evaluate_launch(
        pkg_sim / "launch" / "fake_perception.launch",
        {"sim": "1", "fov_gated": "0", "max_range": "5", "noise_stddev": "0"},
    )
    assert len(nodes) == 1
    _, params = nodes[0]
    assert params["use_sim_time"] is True
    assert params["fov_gated"] is False
    assert isinstance(params["max_range"], float) and params["max_range"] == 5.0
    assert isinstance(params["noise_stddev"], float) and params["noise_stddev"] == 0.0


def test_simulator_launch_preserves_existing_mujoco_gl(monkeypatch):
    pkg_sim = Path(get_package_share_directory("bitbots_mujoco_sim"))

    monkeypatch.delenv("MUJOCO_GL", raising=False)
    _, envs = _evaluate_launch(pkg_sim / "launch" / "simulator.launch", {"web": "True", "vision": "real"})
    assert envs == [("MUJOCO_GL", "egl")]

    _, envs = _evaluate_launch(pkg_sim / "launch" / "simulator.launch", {"web": "1", "vision": "segmentation"})
    assert envs == [("MUJOCO_GL", "egl")]

    _, envs = _evaluate_launch(pkg_sim / "launch" / "simulator.launch", {"web": "True", "vision": "fake_3d"})
    assert envs == []

    _, envs = _evaluate_launch(pkg_sim / "launch" / "simulator.launch", {"web": "True", "vision": "none"})
    assert envs == []

    monkeypatch.setenv("MUJOCO_GL", "osmesa")
    _, envs = _evaluate_launch(pkg_sim / "launch" / "simulator.launch", {"web": "True", "vision": "real"})
    assert envs == []


@pytest.mark.parametrize(
    "vision_mode,expected_camera,expected_seg,expected_fake_perc",
    [
        ("real", True, False, False),
        ("fake_3d", False, False, True),
        ("segmentation", False, True, False),
        ("none", False, False, False),
    ],
)
def test_simulator_launch_vision_enum_modes(vision_mode, expected_camera, expected_seg, expected_fake_perc):
    pkg_sim = Path(get_package_share_directory("bitbots_mujoco_sim"))
    nodes, _ = _evaluate_launch(
        pkg_sim / "launch" / "simulator.launch",
        {"vision": vision_mode, "segmentation_scale": "1"},
    )
    assert [exec_name for exec_name, _ in nodes] == ["sim"]
    sim_params = nodes[0][1]
    assert sim_params["camera_active"] is expected_camera
    assert sim_params["segmentation_vision"] is expected_seg
    assert sim_params["fake_perception"] is expected_fake_perc
    assert isinstance(sim_params["segmentation_scale"], float) and sim_params["segmentation_scale"] == 1.0


@pytest.mark.parametrize(
    "vision_mode,expected_camera,expected_seg,expected_fake_perc",
    [
        ("fake_3d", False, False, True),
        ("segmentation", False, True, False),
        ("none", False, False, False),
    ],
)
def test_simulator_teamplayer_launch_vision_modes_run_in_process_without_standalone_fakers(
    vision_mode, expected_camera, expected_seg, expected_fake_perc
):
    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    nodes, _ = _evaluate_launch(
        pkg_bringup / "launch" / "simulator_teamplayer.launch",
        {
            "vision": vision_mode,
            "motion": "none",
            "behavior": "false",
            "path_planning": "false",
            "game_controller": "false",
            "world_model": "false",
            "localization": "fake",
            "ipm": "false",
        },
    )
    execs = [exec_name for exec_name, _ in nodes]
    assert "perception_faker" not in execs
    assert "localization_faker" not in execs
    assert "field_publisher" not in execs
    sim_params = next(params for exec_name, params in nodes if exec_name == "sim")
    assert sim_params["camera_active"] is expected_camera
    assert sim_params["segmentation_vision"] is expected_seg
    assert sim_params["fake_perception"] is expected_fake_perc
    assert sim_params["fake_localization"] is True


@pytest.mark.parametrize("vision_mode", ["fake_3d", "none"])
def test_simulator_teamplayer_launch_disables_ipm_by_default_without_2d_vision(vision_mode):
    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    nodes, _ = _evaluate_launch(
        pkg_bringup / "launch" / "simulator_teamplayer.launch",
        {
            "vision": vision_mode,
            "motion": "none",
            "behavior": "false",
            "path_planning": "false",
            "game_controller": "false",
            "world_model": "false",
            "localization": "static",
        },
    )
    execs = [exec_name for exec_name, _ in nodes]
    assert "soccer_ipm" not in execs
    assert "ipm_image_node" not in execs


def test_fake_motion_launch_forces_parameter_types():
    pkg_sim = Path(get_package_share_directory("bitbots_mujoco_sim"))
    nodes, _ = _evaluate_launch(
        pkg_sim / "launch" / "fake_motion.launch",
        {
            "sim": "1",
            "odom_drift_stddev": "0",
            "kick_speed_noise_stddev": "1",
            "kick_angle_noise_stddev": "0",
            "kick_heading_bias": "0",
        },
    )
    assert len(nodes) == 1
    exec_name, params = nodes[0]
    assert exec_name == "motion_faker"
    assert params["use_sim_time"] is True
    assert isinstance(params["odom_drift_stddev"], float) and params["odom_drift_stddev"] == 0.0
    assert isinstance(params["kick_speed_noise_stddev"], float) and params["kick_speed_noise_stddev"] == 1.0
    assert isinstance(params["kick_heading_bias"], float) and params["kick_heading_bias"] == 0.0


@pytest.mark.parametrize(
    "vision_mode,kin_model_arg,expected_model",
    [
        ("fake_3d", "auto", "capsule"),
        ("none", "auto", "capsule"),
        ("real", "auto", "piplus"),
        ("segmentation", "auto", "piplus"),
        ("fake_3d", "piplus", "piplus"),
        ("real", "capsule", "capsule"),
    ],
)
def test_simulator_teamplayer_launch_kinematic_motion_and_model_selection(vision_mode, kin_model_arg, expected_model):
    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    nodes, _ = _evaluate_launch(
        pkg_bringup / "launch" / "simulator_teamplayer.launch",
        {
            "vision": vision_mode,
            "motion": "fake",
            "kinematic_robot_model": kin_model_arg,
            "behavior": "false",
            "path_planning": "false",
            "game_controller": "false",
            "world_model": "false",
            "localization": "static",
            "ipm": "false",
        },
    )
    execs = [exec_name for exec_name, _ in nodes]
    assert "motion_faker" not in execs
    assert "robot_state_publisher" not in execs
    assert "walk_node" not in execs
    sim_params = next(params for exec_name, params in nodes if exec_name == "sim")
    assert sim_params["kinematic_motion"] is True
    assert sim_params["fake_motion"] is True
    assert sim_params["kinematic_robot_model"] == expected_model


def test_simulator_teamplayer_launch_2d_backend():
    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    nodes, _ = _evaluate_launch(
        pkg_bringup / "launch" / "simulator_teamplayer.launch",
        {
            "simulator": "2d",
            "vision": "fake_3d",
            "motion": "fake",
            "real_time_factor": "2",
            "behavior": "false",
            "path_planning": "false",
            "game_controller": "false",
            "world_model": "false",
            "localization": "fake",
        },
    )
    execs = [exec_name for exec_name, _ in nodes]
    assert execs.count("sim_2d") == 1
    assert "motion_faker" not in execs
    assert "perception_faker" not in execs
    assert "localization_faker" not in execs
    assert "field_publisher" not in execs
    assert "sim" not in execs
    sim2d_params = next(params for exec_name, params in nodes if exec_name == "sim_2d")
    assert isinstance(sim2d_params["real_time_factor"], float) and sim2d_params["real_time_factor"] == 2.0
    assert sim2d_params["publish_markers"] is False
    assert sim2d_params["fake_motion"] is True
    assert sim2d_params["fake_perception"] is True
    assert sim2d_params["fake_localization"] is True


def test_mujoco_simulation_launch_in_process_fakers_and_bridge_rules(tmp_path):
    import importlib.util

    import yaml

    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    launch_path = pkg_bringup / "launch" / "mujoco_simulation.launch.py"
    spec = importlib.util.spec_from_file_location("mujoco_sim_launch", launch_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    # Zenoh bridge config includes in-process faker topics/actions and drops raw ground_truth/fake_motion bridge traffic
    cfg_path = mod.generate_zenoh_bridge_config(
        [11, 12],
        tmp_path,
        camera_active=False,
        kinematic_motion=True,
        fake_motion=True,
        fake_perception=True,
        fake_localization=True,
        use_autoref=True,
    )
    cfg = yaml.safe_load(cfg_path.read_text())
    pairs = {(r["from_domain"], tuple(r["to_domains"]), r["from_topic"], r["to_topic"]) for r in cfg["rules"]}
    assert (0, (11, 12), "/field/map", "/field/map") in pairs
    assert (0, (11,), "/robot11/tf", "/tf") in pairs
    assert (0, (11,), "/robot11/tf_static", "/tf_static") in pairs
    assert (0, (11,), "/robot11/balls_relative", "/balls_relative") in pairs
    assert (0, (11,), "/robot11/rl_kick/_action/*", "/rl_kick/_action/*") in pairs
    assert (11, (0,), "/cmd_vel", "/robot11/cmd_vel") in pairs
    assert (11, (0,), "/ball_position_relative_filtered", "/robot11/ball_position_relative_filtered") in pairs
    assert not any("ground_truth" in r["from_topic"] or "fake_motion" in r["from_topic"] for r in cfg["rules"])

    # ROS domain_bridge rejects in-process fake_motion loudly because it cannot bridge ROS 2 actions
    with pytest.raises(ValueError, match="domain_bridge:=zenoh"):
        mod.generate_domain_bridge_config(
            11,
            tmp_path,
            camera_active=False,
            kinematic_motion=True,
            fake_motion=True,
        )


def test_sim_2d_launch_rviz_and_record_enable_markers():
    pkg_2d = Path(get_package_share_directory("bitbots_2d_sim"))
    nodes, _ = _evaluate_launch(
        pkg_2d / "launch" / "sim_2d.launch",
        {"rviz": "true", "vision": "none"},
    )
    execs = [exec_name for exec_name, _ in nodes]
    assert "sim_2d" in execs
    assert "rviz2" in execs
    sim2d_params = next(params for exec_name, params in nodes if exec_name == "sim_2d")
    assert sim2d_params["publish_markers"] is True

    nodes_rec, _ = _evaluate_launch(
        pkg_2d / "launch" / "sim_2d.launch",
        {"record_sim": "true", "vision": "none"},
    )
    sim2d_rec = next(params for exec_name, params in nodes_rec if exec_name == "sim_2d")
    assert sim2d_rec["publish_markers"] is True


def test_simulator_teamplayer_launch_accepts_piplus_simple():
    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    nodes, _ = _evaluate_launch(
        pkg_bringup / "launch" / "simulator_teamplayer.launch",
        {
            "robot_type": "piplus_simple",
            "vision": "real",
            "motion": "fake",
            "kinematic_robot_model": "auto",
            "behavior": "false",
            "path_planning": "false",
            "game_controller": "false",
            "world_model": "false",
            "localization": "static",
            "ipm": "false",
        },
    )
    sim_params = next(params for exec_name, params in nodes if exec_name == "sim")
    assert sim_params["robot_type"] == "piplus_simple"
    assert sim_params["kinematic_robot_model"] == "piplus_simple"


def test_simulator_launch_headless_sets_egl_and_passes_params(monkeypatch):
    monkeypatch.delenv("MUJOCO_GL", raising=False)
    pkg_sim = Path(get_package_share_directory("bitbots_mujoco_sim"))
    nodes, envs = _evaluate_launch(
        pkg_sim / "launch" / "simulator.launch",
        {"web": "false", "headless": "true", "vision": "real", "real_time_factor": "0.0"},
    )
    assert envs == [("MUJOCO_GL", "egl")]
    sim_params = next(params for exec_name, params in nodes if exec_name == "sim")
    assert sim_params["web"] is False
    assert sim_params["headless"] is True
    assert sim_params["real_time_factor"] == 0.0


def test_mujoco_simulation_launch_thread_pool_env_defaults_and_overrides():
    import importlib.util

    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    launch_path = pkg_bringup / "launch" / "mujoco_simulation.launch.py"
    spec = importlib.util.spec_from_file_location("mujoco_sim_launch_env", launch_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    # Default simulation child env caps BLAS/OpenMP pools without altering Zenoh runtime
    default_env = mod.build_simulation_process_env(base_env={})
    assert default_env == {
        "OPENBLAS_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
        "MKL_NUM_THREADS": "1",
        "NUMEXPR_NUM_THREADS": "1",
    }
    assert "ZENOH_RUNTIME" not in default_env

    # Explicit user overrides are preserved untouched
    overridden = mod.build_simulation_process_env(
        base_env={"OPENBLAS_NUM_THREADS": "4", "OMP_NUM_THREADS": "2"},
    )
    assert "OPENBLAS_NUM_THREADS" not in overridden
    assert "OMP_NUM_THREADS" not in overridden
    assert overridden == {"MKL_NUM_THREADS": "1", "NUMEXPR_NUM_THREADS": "1"}


def test_mujoco_simulation_launch_zenoh_shm_helpers_and_bridge_config(tmp_path):
    import importlib.util
    import resource

    import yaml

    pkg_bringup = Path(get_package_share_directory("bitbots_bringup"))
    launch_path = pkg_bringup / "launch" / "mujoco_simulation.launch.py"
    spec = importlib.util.spec_from_file_location("mujoco_sim_launch_shm", launch_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    # Clamps SHM pool size to fit small RLIMIT_MEMLOCK hosts, leaves unlimited hosts intact
    assert mod.clamp_shm_alloc_size(64 * 1024 * 1024, memlock_soft_limit=8 * 1024 * 1024) == 4 * 1024 * 1024
    assert mod.clamp_shm_alloc_size(64 * 1024 * 1024, memlock_soft_limit=resource.RLIM_INFINITY) == 64 * 1024 * 1024

    # Preserves existing ZENOH_CONFIG_OVERRIDE while appending SHM enable
    shm_env = mod.build_zenoh_shm_env(
        64 * 1024 * 1024,
        base_env={"ZENOH_CONFIG_OVERRIDE": 'connect/endpoints=["tcp/127.0.0.1:7447"]'},
        memlock_soft_limit=16 * 1024 * 1024 * 1024,
    )
    assert shm_env["ZENOH_CONFIG_OVERRIDE"] == (
        'connect/endpoints=["tcp/127.0.0.1:7447"];transport/shared_memory/enabled=true'
    )
    assert shm_env["ZENOH_SHM_MESSAGE_SIZE_THRESHOLD"] == "65536"
    assert shm_env["ZENOH_SHM_ALLOC_SIZE"] == str(64 * 1024 * 1024)

    # Bridge YAML carries shm flag
    cfg_path = mod.generate_zenoh_bridge_config([11], tmp_path, shm=True)
    assert yaml.safe_load(cfg_path.read_text())["shm"] is True


def test_vision_and_ipm_launch_gate_zenoh_shm_env(monkeypatch):
    pkg_vision = Path(get_package_share_directory("bitbots_vision"))
    pkg_ipm = Path(get_package_share_directory("bitbots_ipm"))

    for key in (
        "BITBOTS_ZENOH_SHM",
        "ZENOH_CONFIG_OVERRIDE",
        "ZENOH_SHM_MESSAGE_SIZE_THRESHOLD",
        "ZENOH_SHM_ALLOC_SIZE",
    ):
        monkeypatch.delenv(key, raising=False)

    _, vis_off = _evaluate_launch(pkg_vision / "launch" / "vision.launch", {"sim": "true"})
    _, ipm_off = _evaluate_launch(pkg_ipm / "launch" / "ipm.launch", {"sim": "true"})
    assert vis_off == []
    assert ipm_off == []

    monkeypatch.setenv("BITBOTS_ZENOH_SHM", "1")
    _, vis_on = _evaluate_launch(pkg_vision / "launch" / "vision.launch", {"sim": "true"})
    _, ipm_on = _evaluate_launch(pkg_ipm / "launch" / "ipm.launch", {"sim": "true"})
    assert dict(vis_on) == {
        "ZENOH_CONFIG_OVERRIDE": "transport/shared_memory/enabled=true",
        "ZENOH_SHM_MESSAGE_SIZE_THRESHOLD": "65536",
        "ZENOH_SHM_ALLOC_SIZE": "4194304",
    }
    assert dict(ipm_on) == {
        "ZENOH_CONFIG_OVERRIDE": "transport/shared_memory/enabled=true",
        "ZENOH_SHM_MESSAGE_SIZE_THRESHOLD": "65536",
        "ZENOH_SHM_ALLOC_SIZE": "65536",
    }
