from dataclasses import dataclass

from bitbots_core.msgs.bitbots_msgs import RobotControlState
from bitbots_core.msgs.game_controller_hsl_interfaces import PlayerStateResponse
from bitbots_core.msgs.geometry_msgs import PointStamped, PoseStamped, PoseWithCovarianceStamped

from bitbots_core import Node, param


@dataclass
class Params:
    robot_state_topic: str = param("robot_state", "State of the HCM", read_only=True)
    pose_topic: str = param("pose_with_covariance", "Pose of the robot (localization)", read_only=True)
    ball_topic: str = param("ball_position_relative_filtered", "Filtered ball position", read_only=True)
    ball_frame_out: str = param("base_footprint", "Frame of the ball in the response", read_only=True)
    response_topic: str = param("player_state_response", "Response for the game controller", read_only=True)
    publish_rate: float = param(1.0, "Rate of the responses in Hz", min=0.0, read_only=True)


class PlayerStateAggregator(Node):
    """Aggregate native robot state into the GameController response interface."""

    FALLEN_STATES = {
        RobotControlState.FALLING,
        RobotControlState.FALLEN,
        RobotControlState.GETTING_UP,
    }

    def __init__(self) -> None:
        # Single threaded like the events executor of the original
        super().__init__("player_state_aggregator", mode="single")

        params = self.params(Params).value
        robot_state_topic = params.robot_state_topic
        pose_topic = params.pose_topic
        ball_topic = params.ball_topic
        self.ball_frame_out = params.ball_frame_out
        response_topic = params.response_topic
        publish_rate = params.publish_rate

        if publish_rate <= 0.0:
            raise ValueError("publish_rate must be greater than zero")

        self._fallen = False
        self._pose: PoseStamped | None = None
        self._relative_ball: PointStamped | None = None
        self._tf_buffer = self.tf

        self._publisher = self.publisher(response_topic, PlayerStateResponse, 1)
        self.subscribe(robot_state_topic, RobotControlState, self._robot_state_callback, 1)
        self.subscribe(pose_topic, PoseWithCovarianceStamped, self._pose_callback, 1)
        self.subscribe(ball_topic, PoseWithCovarianceStamped, self._ball_callback, 1)
        self.timer(1.0 / publish_rate, self._publish)

    def _robot_state_callback(self, msg: RobotControlState) -> None:
        self._fallen = msg.state in self.FALLEN_STATES

    def _pose_callback(self, msg: PoseWithCovarianceStamped) -> None:
        self._pose = PoseStamped(header=msg.header, pose=msg.pose.pose)

    def _ball_callback(self, msg: PoseWithCovarianceStamped) -> None:
        self._relative_ball = PointStamped(header=msg.header, point=msg.pose.pose.position)

    def build_response(self) -> PlayerStateResponse:
        """Build a consistent snapshot from the most recently received data."""
        response = PlayerStateResponse()
        response.header.stamp = self.now().to_msg()
        response.fallen = self._fallen

        if self._pose is not None:
            response.pose = self._pose

        if self._relative_ball is not None:
            try:
                response.ball = self._tf_buffer.transform(self._relative_ball, self.ball_frame_out)
            except Exception as e:
                self.log.warning(str(e), throttle_duration_sec=10.0)
                pass

        return response

    def _publish(self) -> None:
        self._publisher.publish(self.build_response())


def main() -> None:
    node = PlayerStateAggregator()
    try:
        node.spin()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
