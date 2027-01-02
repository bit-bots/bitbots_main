from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters


@pytest.mark.parametrize("delay", ["5", "2.5"])
def test_auto_start_delay_is_passed_as_float(delay: str):
    """The node declares the parameter as a double and rejects integers."""
    launch_file = Path(get_package_share_directory("bitbots_mujoco_sim")) / "launch" / "simulator.launch"
    context = LaunchContext()
    context.launch_configurations["autoref_auto_start_delay"] = delay
    entities = AnyLaunchDescriptionSource(str(launch_file)).get_launch_description(context).entities
    for entity in entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    node = next(entity for entity in entities if isinstance(entity, Node))

    parameters: dict = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        if isinstance(entry, dict):
            parameters.update(entry)
    assert parameters["autoref_auto_start_delay"] == float(delay)
    assert isinstance(parameters["autoref_auto_start_delay"], float)
