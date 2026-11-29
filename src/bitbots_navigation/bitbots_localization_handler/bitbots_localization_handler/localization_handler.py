#!/usr/bin/env python3
import os

from bitbots_core import Node
from bitbots_core.msgs.bitbots_msgs import RobotControlState
from bitbots_core.msgs.builtin_interfaces import Time as TimeMsg
from bitbots_core.msgs.game_controller_hsl_interfaces import GameState
from bitbots_core.msgs.geometry_msgs import PoseWithCovarianceStamped
from bitbots_core.msgs.sensor_msgs import Imu
from bitbots_localization_handler import localization_dsd
from bitbots_localization_handler.localization_dsd.localization_blackboard import LocalizationBlackboard
from dynamic_stack_decider.dsd import DSD


def init(node: Node):
    # Create blackboard to store state
    blackboard = LocalizationBlackboard(node)

    # Create DSD
    dsd = DSD(blackboard, "debug/dsd/localization", node)

    # Register dsd related files
    dsd.register_actions(localization_dsd.actions.__path__[0])
    dsd.register_decisions(localization_dsd.decisions.__path__[0])
    dsd.load_behavior(os.path.join(localization_dsd.__path__[0], "localization.dsd"))

    # Create subscribers
    node.subscribe("pose_with_covariance", PoseWithCovarianceStamped, blackboard._callback_pose, 1)
    node.subscribe("gamestate", GameState, blackboard.gamestate.gamestate_callback, 1)
    node.subscribe("robot_state", RobotControlState, blackboard._callback_robot_control_state, 1)
    node.subscribe("/imu/data", Imu, blackboard._callback_imu, 1)
    node.subscribe("whistle_detected", TimeMsg, blackboard.whistle_detection_callback, 1)

    return dsd


def main():
    # Create node (all callbacks in one thread, like the events executor of the original)
    node = Node("bitbots_localization_handler", mode="single")

    # Create DSD, blackboard, etc.
    dsd = init(node)

    # Create timer to update DSD
    node.timer(1 / 25.0, dsd.update)

    # Spin
    try:
        node.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
