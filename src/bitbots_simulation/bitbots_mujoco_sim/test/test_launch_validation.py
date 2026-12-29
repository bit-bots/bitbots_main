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
    "vision_mode,expected_camera,expected_seg,expected_execs",
    [
        ("real", True, False, ["sim"]),
        ("fake_3d", False, False, ["sim", "perception_faker"]),
        ("segmentation", False, True, ["sim"]),
        ("none", False, False, ["sim"]),
    ],
)
def test_simulator_launch_vision_enum_modes(vision_mode, expected_camera, expected_seg, expected_execs):
    pkg_sim = Path(get_package_share_directory("bitbots_mujoco_sim"))
    nodes, _ = _evaluate_launch(
        pkg_sim / "launch" / "simulator.launch",
        {"vision": vision_mode, "segmentation_scale": "1"},
    )
    assert [exec_name for exec_name, _ in nodes] == expected_execs
    sim_params = nodes[0][1]
    assert sim_params["camera_active"] is expected_camera
    assert sim_params["segmentation_vision"] is expected_seg
    assert isinstance(sim_params["segmentation_scale"], float) and sim_params["segmentation_scale"] == 1.0


@pytest.mark.parametrize(
    "vision_mode,expected_fakers,expected_camera,expected_seg",
    [
        ("fake_3d", ["perception_faker"], False, False),
        ("segmentation", [], False, True),
        ("none", [], False, False),
    ],
)
def test_simulator_teamplayer_launch_vision_modes_start_no_duplicate_fakers(
    vision_mode, expected_fakers, expected_camera, expected_seg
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
            "localization": "static",
            "ipm": "false",
        },
    )
    execs = [exec_name for exec_name, _ in nodes]
    fakers = [e for e in execs if e == "perception_faker"]
    assert fakers == expected_fakers
    sim_params = next(params for exec_name, params in nodes if exec_name == "sim")
    assert sim_params["camera_active"] is expected_camera
    assert sim_params["segmentation_vision"] is expected_seg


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
    assert "motion_faker" in execs
    assert "robot_state_publisher" not in execs
    assert "walk_node" not in execs
    sim_params = next(params for exec_name, params in nodes if exec_name == "sim")
    assert sim_params["kinematic_motion"] is True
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
            "localization": "static",
        },
    )
    execs = [exec_name for exec_name, _ in nodes]
    assert execs.count("sim_2d") == 1
    assert execs.count("motion_faker") == 1
    assert execs.count("perception_faker") == 1
    assert "sim" not in execs
    sim2d_params = next(params for exec_name, params in nodes if exec_name == "sim_2d")
    assert isinstance(sim2d_params["real_time_factor"], float) and sim2d_params["real_time_factor"] == 2.0
    assert sim2d_params["publish_markers"] is False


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
