#!/usr/bin/env python3

import struct
import threading
from dataclasses import dataclass, field

import transforms3d
from numpy import double

import bitbots_team_communication.robocup_extension_pb2 as Proto  # noqa: N812
from bitbots_core import Duration, Node, Time, param
from bitbots_core import LookupError as TransformException
from bitbots_core.msgs.bitbots_msgs import Strategy, TeamData
from bitbots_core.msgs.builtin_interfaces import Time as TimeMsg
from bitbots_core.msgs.game_controller_hsl_interfaces import GameState
from bitbots_core.msgs.geometry_msgs import (
    PointStamped,
    PoseStamped,
    PoseWithCovarianceStamped,
    Quaternion,
    Twist,
    TwistWithCovarianceStamped,
)
from bitbots_core.msgs.soccer_vision_3d_msgs import Robot, RobotArray
from bitbots_core.msgs.std_msgs import Float32, Header
from bitbots_team_communication.communication import SocketCommunication
from bitbots_team_communication.converter.robocup_protocol_converter import RobocupProtocolConverter, TeamColor


@dataclass
class Topics:
    team_data_topic: str = param("team_data", "Received team data", read_only=True)
    strategy_topic: str = param("strategy", "Own strategy", read_only=True)
    time_to_ball_topic: str = param("time_to_ball", "Own time to the ball", read_only=True)
    pose_topic: str = param("pose_with_covariance", "Own pose", read_only=True)
    ball_topic: str = param("ball_position_relative_filtered", "Filtered ball position", read_only=True)
    ball_velocity_topic: str = param("ball_relative_movement", "Ball velocity", read_only=True)
    robots_topic: str = param("robots_relative", "Detected robots", read_only=True)
    cmd_vel_topic: str = param("cmd_vel", "Walk command", read_only=True)
    gamestate_topic: str = param("gamestate", "Game state", read_only=True)
    move_base_goal_topic: str = param("move_base/current_goal", "Current navigation goal", read_only=True)


@dataclass
class Params:
    target_ip: str = param(
        "auto",
        "UDP target address (auto: broadcast address of the connected Wi-Fi interface, loopback: local mode)",
        read_only=True,
    )
    target_port: int = param(10006, "Target port (not in local mode)", read_only=True)
    receive_port: int = param(10006, "Receive port (not in local mode)", read_only=True)
    local_target_ports: list[int] = param(
        [4001, 4002, 4003, 4004], "Ports of the players in local mode (offset by 10 * team id)", read_only=True
    )
    rate: int = param(2, "Rate of sent messages in Hz", min=1, read_only=True)
    increase_rate_during_kick_factor: int = param(1, "Rate factor while kicking", min=1, read_only=True)
    always_publish_during_kick: bool = param(
        False, "Always send while kicking instead of only when the kick starts", read_only=True
    )
    avg_walking_speed: float = param(0.2, "Average walking speed in m/s", min=0.0, read_only=True)
    lifetime: int = param(1, "Lifetime of the data in s", min=0, read_only=True)
    max_message_size: int = param(512, "Maximum size of a serialized message in bytes", min=1, read_only=True)
    map_frame: str = param("map", "Map frame", read_only=True)
    topics: Topics = field(default_factory=Topics)


class TeamCommunication:
    def __init__(self):
        # The original ran all callbacks on one events executor in a background thread
        self.node = Node("team_comm", mode="single")
        self.logger = self.node.log

        self.logger.info("Initializing bitbots_team_communication...")
        params_blackboard = self.node.blackboard.get_many(["bot_id", "team_id", "team_color"])
        self.player_id = params_blackboard["bot_id"]
        self.team_id = params_blackboard["team_id"]
        self.team_color_id = params_blackboard["team_color"]

        self.protocol_converter = RobocupProtocolConverter(TeamColor(self.team_color_id))

        params = self.node.params(Params).value
        self.logger.info(f"Starting for {self.player_id} in team {self.team_id}...")
        self.socket_communication = SocketCommunication(
            params, self.node.clock.is_sim_time, self.logger, self.team_id, self.player_id
        )

        self.rate: int = params.rate
        self.increase_rate_during_kick_factor: int = params.increase_rate_during_kick_factor
        self.always_publish_during_kick: bool = params.always_publish_during_kick
        self.lifetime: int = params.lifetime
        self.max_message_size: int = params.max_message_size
        self.avg_walking_speed: float = params.avg_walking_speed

        self.topics = params.topics
        self.map_frame: str = params.map_frame

        self.create_publishers()
        self.create_subscribers()

        self.set_state_defaults()

        self.tf_buffer = self.node.tf

        self.run_spin_in_thread()
        self.try_to_establish_connection()

        self.actual_rate = self.rate * self.increase_rate_during_kick_factor
        self.counter = 0
        self.last_action = None

        # The timers of the core stack follow the node clock (also simulation time), so the manual /clock based timer
        # of the ROS 2 version (workaround for https://github.com/ros2/rclcpp/issues/2535) is not needed
        self.node.timer(1 / self.actual_rate, self.high_rate_cb)
        self.receive_forever()

    def high_rate_cb(self):
        # Gets called at actual_rate
        self.counter += 1
        if self.counter >= self.increase_rate_during_kick_factor:
            # Gets called at rate
            self.send_message()
            self.counter = 0
        elif self.strategy:
            if self.always_publish_during_kick and self.strategy.action == Strategy.ACTION_KICKING:
                self.send_message()
            elif self.last_action != self.strategy.action and self.strategy.action == Strategy.ACTION_KICKING:
                self.send_message()
            self.last_action = self.strategy.action

    def spin(self):
        try:
            self.node.spin()
        except KeyboardInterrupt:
            pass

    def run_spin_in_thread(self):
        # The socket is read in the main thread, the callbacks run in this one
        thread = threading.Thread(target=self.spin, daemon=True)
        thread.start()

    def set_state_defaults(self):
        self.gamestate: GameState | None = None
        self.pose: PoseWithCovarianceStamped | None = None
        self.cmd_vel: Twist | None = None
        self.cmd_vel_time: TimeMsg | None = None
        self.ball: PointStamped | None = None
        self.ball_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.ball_covariance: list[double] = []
        self.strategy: Strategy | None = None
        self.strategy_time: TimeMsg | None = None
        self.time_to_ball: float | None = None
        self.time_to_ball_time: TimeMsg | None = None
        self.seen_robots: RobotArray | None = None
        self.move_base_goal: PoseStamped | None = None

    def try_to_establish_connection(self):
        # we will try multiple times till we manage to get a connection
        while self.node.ok() and not self.socket_communication.is_setup():
            self.socket_communication.establish_connection()
            self.node.clock.sleep(1.0)

    def create_publishers(self):
        self.team_data_publisher = self.node.publisher(self.topics.team_data_topic, TeamData, 1)

    def create_subscribers(self):
        self.node.subscribe(self.topics.gamestate_topic, GameState, self.gamestate_cb, 1)
        self.node.subscribe(self.topics.pose_topic, PoseWithCovarianceStamped, self.pose_cb, 1)
        self.node.subscribe(self.topics.cmd_vel_topic, Twist, self.cmd_vel_cb, 1)
        self.node.subscribe(self.topics.ball_topic, PoseWithCovarianceStamped, self.ball_cb, 1)
        self.node.subscribe(self.topics.ball_velocity_topic, TwistWithCovarianceStamped, self.ball_velocity_cb, 1)
        self.node.subscribe(self.topics.strategy_topic, Strategy, self.strategy_cb, 1)
        self.node.subscribe(self.topics.time_to_ball_topic, Float32, self.time_to_ball_cb, 1)
        self.node.subscribe(self.topics.robots_topic, RobotArray, self.robots_cb, 1)
        self.node.subscribe(self.topics.move_base_goal_topic, PoseStamped, self.move_base_goal_cb, 1)

    def gamestate_cb(self, msg: GameState):
        self.gamestate = msg

    def pose_cb(self, msg: PoseWithCovarianceStamped):
        self.pose = msg

    def cmd_vel_cb(self, msg: Twist):
        self.cmd_vel = msg
        self.cmd_vel_time = self.get_current_time().to_msg()

    def strategy_cb(self, msg: Strategy):
        self.strategy = msg
        self.strategy_time = self.get_current_time().to_msg()

    def time_to_ball_cb(self, msg: Float32):
        self.time_to_ball = msg.data
        self.time_to_ball_time = self.get_current_time().to_msg()

    def move_base_goal_cb(self, msg: PoseStamped):
        self.move_base_goal = msg

    def robots_cb(self, msg: RobotArray):
        def transform_to_map(robot_relative: Robot) -> Robot | None:
            # @TODO: check if this is not handled by the transform itself
            robot_pose = PoseStamped(header=msg.header, pose=robot_relative.bb.center)
            try:
                robot_on_map = self.transform_to_map_frame(robot_pose)
                robot_relative.bb.center = robot_on_map.pose
                return robot_relative
            except TransformException as err:
                self.logger.error(f"Could not transform robot to map frame: {err}")
                return None

        robots_on_map: list[Robot] = list(filter(None, map(transform_to_map, msg.robots)))
        self.seen_robots = RobotArray(header=msg.header, robots=robots_on_map)
        self.seen_robots.header.frame_id = self.map_frame

    def ball_cb(self, msg: PoseWithCovarianceStamped):
        ball_point = PointStamped(header=msg.header, point=msg.pose.pose.position)
        try:
            self.ball = self.transform_to_map_frame(ball_point)
            self.ball_covariance = msg.pose.covariance
        except TransformException as err:
            self.logger.error(f"Could not transform ball to map frame: {err}")

    def ball_velocity_cb(self, msg: TwistWithCovarianceStamped):
        self.ball_velocity = (
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.angular.z,
        )

    def transform_to_map_frame(self, field, timeout_in_s=0.3):
        return self.tf_buffer.transform(field, self.map_frame, timeout=timeout_in_s)

    def receive_forever(self):
        while self.node.ok():
            try:
                message = self.socket_communication.receive_message()
            except (TimeoutError, struct.error):
                continue

            if message:
                self.handle_message(message)

    def handle_message(self, string_message: bytes):
        message = Proto.Message()
        message.ParseFromString(string_message)

        if self.should_message_be_discarded(message):
            self.logger.debug(
                f"Discarding msg by player {message.current_pose.player_id} "
                + f"in team {message.current_pose.team} at {message.timestamp.seconds}"
            )
            return

        team_data = self.protocol_converter.convert_from_message(message, self.create_team_data())
        self.team_data_publisher.publish(team_data)

    def send_message(self):
        if not self.is_robot_allowed_to_send_message():
            self.logger.debug("Robot is not allowed to send message")
            return

        now = self.get_current_time()
        msg = self.create_empty_message(now)

        def is_still_valid(time: TimeMsg | None) -> bool:
            return (time is not None) and (now - Time.from_msg(time) < Duration.from_seconds(self.lifetime))

        message = self.protocol_converter.convert_to_message(self, msg, is_still_valid)
        proto_msg = message.SerializeToString()
        message_size = len(proto_msg)
        if message_size > self.max_message_size:
            self.logger.warning(
                f"Team_com msg not sent, because size {message_size} bytes is above the maximum of "
                f"{self.max_message_size} bytes"
            )
        else:
            self.logger.debug(f"Sending msg with size {message_size} bytes")
            self.socket_communication.send_message(proto_msg)

    def create_empty_message(self, now: Time) -> Proto.Message:
        message = Proto.Message()
        seconds, nanoseconds = now.seconds_nanoseconds()
        message.timestamp.seconds = seconds
        message.timestamp.nanos = nanoseconds
        return message

    def create_team_data(self) -> TeamData:
        return TeamData(header=self.create_header_with_own_time())

    def create_header_with_own_time(self) -> Header:
        return Header(stamp=self.get_current_time().to_msg(), frame_id=self.map_frame)

    def should_message_be_discarded(self, message: Proto.Message) -> bool:
        player_id = message.current_pose.player_id
        team_id = message.current_pose.team

        is_own_message = player_id == self.player_id
        is_message_from_oposite_team = team_id != self.team_id

        return is_own_message or is_message_from_oposite_team

    def is_robot_allowed_to_send_message(self) -> bool:
        return self.gamestate is not None and not self.gamestate.penalized and not self.gamestate.message_budget < 40

    def get_current_time(self) -> Time:
        return self.node.now()

    def extract_orientation_yaw_angle(self, quaternion: Quaternion):
        angles = self.convert_to_euler(quaternion)
        theta = angles[2]
        return theta

    def convert_to_euler(self, quaternion: Quaternion):
        return transforms3d.euler.quat2euler([quaternion.w, quaternion.x, quaternion.y, quaternion.z])


def main():
    TeamCommunication()


if __name__ == "__main__":
    main()
