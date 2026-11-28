from dataclasses import dataclass

import numpy as np
from bitbots_core.geometry import do_transform_pose, numpify
from bitbots_core.msgs import soccer_vision_3d_msgs as sv3dm
from bitbots_core.msgs import soccer_vision_attribute_msgs as svam
from bitbots_core.msgs.bitbots_msgs import TeamData
from bitbots_core.msgs.std_msgs import Header

from bitbots_core import LookupError as TfLookupError
from bitbots_core import Node, Time, param


@dataclass
class Params:
    robot_observation_topic: str = param("robots_relative", "Robot detections of the vision", read_only=True)
    team_data_topic: str = param("team_data", "Team communication data", read_only=True)
    robots_publish_topic: str = param("robots_relative_filtered", "Filtered robots", read_only=True)
    filter_frame: str = param("map", "Frame in which the robots are filtered", read_only=True)
    robot_dummy_size: float = param(0.4, "Size of the robots created from team data (m)", min=0.0)
    robot_merge_distance: float = param(0.5, "Detections closer than this (m) are merged", min=0.0)
    robot_storage_time: float = param(10e9, "Time (ns) after which detections are forgotten", min=0.0)
    team_data_timeout: float = param(1e9, "Time (ns) after which team data is ignored", min=0.0)


class RobotFilter:
    def __init__(self, node: Node):
        self.node = node
        self.tf_buffer = node.tf

        self.robots: list[tuple[sv3dm.Robot, Time]] = list()
        self.team: dict[int, TeamData] = dict()

        params = node.params(Params).value
        self.filter_frame = params.filter_frame
        self.robot_dummy_size = params.robot_dummy_size
        self.robot_merge_distance = params.robot_merge_distance
        self.robot_storage_time = params.robot_storage_time
        self.team_data_timeout = params.team_data_timeout

        node.subscribe(params.robot_observation_topic, sv3dm.RobotArray, self._robot_vision_callback, 5)
        node.subscribe(params.team_data_topic, TeamData, self._team_data_callback, 5)
        self.robot_obstacle_publisher = node.publisher(params.robots_publish_topic, sv3dm.RobotArray, 1)
        node.timer(1 / 20, self.publish_obstacles)

    def publish_obstacles(self):
        # Set current timestamp and frame
        dummy_header = Header()
        dummy_header.stamp = self.node.now().to_msg()
        dummy_header.frame_id = self.filter_frame

        # Cleanup robot obstacles
        self.robots = list(
            filter(
                lambda robot: abs((self.node.now() - Time.from_msg(robot[1])).nanoseconds) < self.robot_storage_time,
                self.robots,
            )
        )

        # Convert TeamData to Robot Observation
        def build_robot_detection_from_team_data(msg: TeamData) -> sv3dm.Robot:
            robot = sv3dm.Robot()
            robot.bb.center = msg.robot_position.pose
            robot.bb.size.x = self.robot_dummy_size
            robot.bb.size.y = self.robot_dummy_size
            robot.bb.size.z = 1.0
            robot.attributes.team = svam.Robot.TEAM_OWN
            robot.attributes.player_number = msg.robot_id
            return robot

        def is_team_data_fresh(msg: TeamData) -> bool:
            return (self.node.now() - Time.from_msg(msg.header.stamp)).nanoseconds < self.team_data_timeout

        # We don't need the time stamps and we want a new list, so the team data is only applied temporarily
        robots = [robot_msg for robot_msg, _ in self.robots]

        # Add Team Mates (if the data is fresh enough)
        robots.extend(map(build_robot_detection_from_team_data, filter(is_team_data_fresh, self.team.values())))

        # Publish the robot obstacles
        self.robot_obstacle_publisher.publish(sv3dm.RobotArray(header=dummy_header, robots=robots))

    def _robot_vision_callback(self, msg: sv3dm.RobotArray):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.filter_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp), timeout=1.0
            )
        except TfLookupError as e:
            self.node.log.warning(str(e))
            return

        robot: sv3dm.Robot
        for robot in msg.robots:
            # Transfrom robot to map frame
            robot.bb.center = do_transform_pose(robot.bb.center, transform)
            # Update robots that are close together
            cleaned_robots = []
            old_robot: sv3dm.Robot
            for old_robot, stamp in self.robots:
                # Check if there is another robot in memory close to it
                distance = np.linalg.norm(numpify(robot.bb.center.position) - numpify(old_robot.bb.center.position))
                if distance > self.robot_merge_distance:
                    cleaned_robots.append((old_robot, stamp))
            # Update our robot list with a new list that does not contain the duplicates
            self.robots = cleaned_robots
            # Append our new robots
            self.robots.append((robot, msg.header.stamp))

    def _team_data_callback(self, msg: TeamData):
        self.team[msg.robot_id] = msg


def main():
    # The original ran on a single threaded executor, keep its callback semantics
    node = Node("bitbots_robot_filter", mode="single")
    RobotFilter(node)
    node.spin()


if __name__ == "__main__":
    main()
