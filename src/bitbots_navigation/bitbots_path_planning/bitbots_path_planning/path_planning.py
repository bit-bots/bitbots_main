import bitbots_core.msgs.soccer_vision_3d_msgs as sv3dm
from bitbots_core.msgs.geometry_msgs import PointStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from bitbots_core.msgs.nav_msgs import Path
from bitbots_core.msgs.std_msgs import Bool, Empty

from bitbots_path_planning import NodeWithConfig
from bitbots_path_planning.controller import Controller
from bitbots_path_planning.planner import VisibilityPlanner


class PathPlanning(NodeWithConfig):
    """
    A minimal python path planning.
    """

    def __init__(self) -> None:
        super().__init__("bitbots_path_planning")

        # The tf buffer of the node (its history length is fixed, tf_buffer_duration is not used)
        self.tf_buffer = self.tf

        self.planner = VisibilityPlanner(node=self, buffer=self.tf_buffer)
        self.controller = Controller(node=self, buffer=self.tf_buffer)

        # Subscriber
        self.subscribe(self.config.map.ball_update_topic, PoseWithCovarianceStamped, self.planner.set_ball, 5)
        self.subscribe(self.config.map.robot_update_topic, sv3dm.RobotArray, self.planner.set_robots, 5)
        self.goal_sub = self.subscribe("goal_pose", PoseStamped, self.planner.set_goal, 5)
        self.subscribe("pathfinding/cancel", Empty, lambda _: self.planner.cancel_goal(), 5)
        self.subscribe(
            "ball_obstacle_active",
            Bool,
            lambda msg: self.planner.avoid_ball(msg.data),  # type: ignore
            5,
        )

        # Publisher (the never used visibility_graph publisher of the original is not ported)
        self.cmd_vel_pub = self.publisher("cmd_vel", Twist, 1)
        self.path_pub = self.publisher("path", Path, 1)
        self.carrot_pub = self.publisher("carrot", PointStamped, 1)

        # Timer that updates the path and command velocity at a given rate
        self.timer(1 / self.config.rate, self.step)

    def step(self) -> None:
        """
        Performs a single step of the path planning
        """
        # Pick up reconfigured parameters
        self.config = self.param_listener.value
        try:
            if self.planner.active():
                # Calculate the path to the goal pose considering the current map
                path = self.planner.step()
                # Publish the path for visualization
                self.path_pub.publish(path)
                # Calculate the command velocity to follow the given path
                cmd_vel, carrot_point = self.controller.step(path)
                # Publish the walk command to control the robot
                self.cmd_vel_pub.publish(cmd_vel)
                # Publish the carrot point for visualization
                self.carrot_pub.publish(carrot_point)
        except Exception as e:
            self.log.error(f"Caught exception during calculation of path planning step: {e}")


def main():
    node = PathPlanning()
    try:
        node.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
