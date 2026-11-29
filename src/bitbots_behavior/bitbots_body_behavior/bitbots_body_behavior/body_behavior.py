import os

from bitbots_blackboard.body_blackboard import BodyBlackboard
from bitbots_body_behavior import behavior_dsd
from bitbots_core import Node
from bitbots_core.msgs.bitbots_msgs import RobotControlState, TeamData
from bitbots_core.msgs.builtin_interfaces import Time as TimeMsg
from bitbots_core.msgs.game_controller_hsl_interfaces import GameState
from bitbots_core.msgs.geometry_msgs import PoseWithCovarianceStamped, Twist
from bitbots_core.msgs.soccer_vision_3d_msgs import RobotArray
from dynamic_stack_decider.dsd import DSD


class BodyDSD:
    def __init__(self, node: Node):
        self.counter = 0
        self.step_running = False
        self.node = node

        # The tf buffer of the node (the original kept 30 s of transforms)
        self.tf_buffer = node.tf

        blackboard = BodyBlackboard(node, self.tf_buffer)
        self.dsd = DSD(blackboard, "debug/dsd/body_behavior", node)  # TODO: use config

        self.dsd.register_actions(behavior_dsd.actions.__path__[0])
        self.dsd.register_decisions(behavior_dsd.decisions.__path__[0])

        dsd_file: str = node.get_param("dsd_file")
        self.dsd.load_behavior(os.path.join(behavior_dsd.__path__[0], dsd_file))

        node.subscribe(
            "ball_position_relative_filtered",
            PoseWithCovarianceStamped,
            blackboard.world_model.ball_filtered_callback,
            1,
        )
        node.subscribe("gamestate", GameState, blackboard.gamestate.gamestate_callback, 1)
        node.subscribe("team_data", TeamData, blackboard.team_data.team_data_callback, 10)
        node.subscribe("robots_relative_filtered", RobotArray, blackboard.costmap.robot_callback, 1)
        node.subscribe("robots_relative_filtered", RobotArray, blackboard.world_model.robot_callback, 1)
        node.subscribe("robot_state", RobotControlState, blackboard.misc.robot_state_callback, 1)
        node.subscribe("cmd_vel", Twist, blackboard.pathfinding.cmd_vel_cb, 1)
        node.subscribe("whistle_detected", TimeMsg, blackboard.gamestate.whistle_detection_callback, 1)

    def loop(self):
        try:
            self.dsd.update()
            blackboard: BodyBlackboard = self.dsd.blackboard
            blackboard.team_data.publish_strategy()
            blackboard.team_data.publish_time_to_ball()
            self.counter = (self.counter + 1) % blackboard.config["time_to_ball_divider"]
            if self.counter == 0:
                blackboard.pathfinding.calculate_time_to_ball()
            blackboard.clear_cache()
        except Exception as e:
            import traceback

            traceback.print_exc()
            self.node.log.error(str(e))


def main():
    # The original ran all callbacks on one events executor and read its free form configuration tree from the
    # parameter files (automatically_declare_parameters_from_overrides)
    node = Node("body_behavior", mode="single", allow_undeclared_params=True)
    body_dsd = BodyDSD(node)
    node.timer(1 / 60.0, body_dsd.loop)
    try:
        node.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
