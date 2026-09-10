import math
from typing import Optional

import numpy as np
from bitbots_tf_buffer import Buffer
from geometry_msgs.msg import PoseStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool

from bitbots_rl_motion.handlers import Handler


def _wrap_to_pi(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _heading_from_quat_xyzw(x: float, y: float, z: float, w: float) -> float:
    """Heading of an xyzw quaternion, in the convention used during training.

    mjlab's ``heading_w`` rotates the body forward axis into the world and takes
    ``atan2(forward_y, forward_x)`` -- i.e. the yaw of the forward vector, not the
    yaw-from-quaternion shortcut the path command uses. The goal-pose command was
    trained against ``heading_w``, so the same formula is used here to keep the
    observation in distribution.
    """
    # forward = R(q) @ [1, 0, 0]
    fwd_x = 1.0 - 2.0 * (y * y + z * z)
    fwd_y = 2.0 * (x * y + z * w)
    return math.atan2(fwd_y, fwd_x)


class GoalPoseHandler(Handler):
    """Builds the go-to-pose command from a single goal pose.

    This is the path-planning goal pose (a ``geometry_msgs/PoseStamped``), given
    on its own topic rather than as a full reference path. The command observation
    mirrors mjlab's :class:`GoalPoseCommand`:

        [dx_b, dy_b, cos(yaw_err), sin(yaw_err)]

    where ``(dx_b, dy_b)`` is the goal position in the robot base frame and
    ``yaw_err`` is the wrapped error to the goal orientation. The goal is anchored
    in a world frame (``goal_pose.frame``, odom by default) on receipt; the robot
    pose inside it is looked up from tf at the control rate, so the observation
    follows the robot toward the goal without the goal being resent.
    """

    def __init__(self, node):
        self._node = node

        self._frame = str(node.declare_parameter("goal_pose.frame", "odom").value)
        # Training reads the base pose from the root link, so the base link (not
        # the base footprint) is used here.
        self._base_frame = str(node.declare_parameter("goal_pose.base_frame", "base_link").value)
        # Distinct from the path planner's "goal_pose" input: this goal goes
        # straight to the policy, not through the planner (which would yield a path).
        topic = str(node.declare_parameter("goal_pose.topic", "goal_pose_command").value)

        # Distance / orientation gate reported through ``is_at_goal``.
        self._near_goal_threshold = float(node.declare_parameter("goal_pose.near_goal_threshold", 0.3).value)
        self._near_goal_yaw_threshold = float(node.declare_parameter("goal_pose.near_goal_yaw_threshold", 0.3).value)
        self._max_pose_age = float(node.declare_parameter("goal_pose.max_pose_age", 0.5).value)

        self._tf_buffer = Buffer(node=node)

        # Goal in the world frame. None while no goal is set.
        self._goal_xy: Optional[np.ndarray] = None
        self._goal_yaw = 0.0
        # Receipt time (node clock) of the last goal, for "last command wins".
        self._last_command_time: Optional[Time] = None

        # Robot pose in self._frame, refreshed from tf at the control rate.
        self._pose: Optional[np.ndarray] = None  # (3,) [x, y, heading]
        self._pose_stamp: Optional[Time] = None

        # Derived state, rebuilt on every update().
        self._command = np.zeros(4, dtype=np.float32)
        self._dist_to_goal = math.inf
        self._yaw_err = 0.0
        self._at_goal = False

        node.create_subscription(PoseStamped, topic, self._goal_callback, 1)
        self._goal_reached_pub = node.create_publisher(
            Bool, "goal_pose_reached", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self._published_goal_reached: Optional[bool] = None

        node.create_timer(node.get_parameter("phase.control_dt").value, self.update)

    # ------------------------------------------------------------------ #
    # goal input
    # ------------------------------------------------------------------ #
    def _goal_callback(self, msg: PoseStamped) -> None:
        position = np.array([msg.pose.position.x, msg.pose.position.y])
        q = msg.pose.orientation
        yaw = _heading_from_quat_xyzw(q.x, q.y, q.z, q.w)

        frame = msg.header.frame_id or self._frame
        if frame != self._frame:
            transformed = self._transform_to_world(position, yaw, frame, msg.header.stamp)
            if transformed is None:
                return  # Keep the previous goal rather than following a wrong one.
            position, yaw = transformed

        self._goal_xy = position
        self._goal_yaw = yaw
        self._last_command_time = self._node.get_clock().now()

    def _transform_to_world(self, position, yaw, frame, stamp):
        try:
            transform = self._tf_buffer.lookup_transform(self._frame, frame, Time.from_msg(stamp))
        except Exception:
            try:
                transform = self._tf_buffer.lookup_transform(self._frame, frame, Time())
            except Exception as e:
                self._node.get_logger().warning(
                    f"Could not transform the goal from {frame} to {self._frame}: {e}",
                    throttle_duration_sec=1.0,
                )
                return None
        t = transform.transform.translation
        r = transform.transform.rotation
        tf_yaw = _heading_from_quat_xyzw(r.x, r.y, r.z, r.w)
        cos_yaw, sin_yaw = math.cos(tf_yaw), math.sin(tf_yaw)
        rotated = np.array(
            [
                cos_yaw * position[0] - sin_yaw * position[1] + t.x,
                sin_yaw * position[0] + cos_yaw * position[1] + t.y,
            ]
        )
        return rotated, _wrap_to_pi(yaw + tf_yaw)

    def clear_goal(self) -> None:
        self._goal_xy = None
        self._last_command_time = None
        self._dist_to_goal = math.inf
        self._at_goal = False
        self._publish_goal_reached()

    # ------------------------------------------------------------------ #
    # per-step update
    # ------------------------------------------------------------------ #
    def update(self) -> None:
        self._update_pose()
        if self._goal_xy is None or self._pose is None:
            return
        self._update_command()
        self._publish_goal_reached()

    def _update_pose(self) -> None:
        try:
            transform = self._tf_buffer.lookup_transform(self._frame, self._base_frame, Time())
        except Exception as e:
            self._node.get_logger().warning(
                f"Could not look up {self._base_frame} in {self._frame}: {e}",
                throttle_duration_sec=1.0,
            )
            return
        t = transform.transform.translation
        r = transform.transform.rotation
        self._pose = np.array([t.x, t.y, _heading_from_quat_xyzw(r.x, r.y, r.z, r.w)])
        self._pose_stamp = self._node.get_clock().now()

    def _update_command(self) -> None:
        assert self._goal_xy is not None and self._pose is not None
        position, heading = self._pose[:2], float(self._pose[2])

        delta = self._goal_xy - position
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        dx_b = cos_h * delta[0] + sin_h * delta[1]
        dy_b = -sin_h * delta[0] + cos_h * delta[1]

        self._dist_to_goal = float(np.linalg.norm(delta))
        self._yaw_err = _wrap_to_pi(self._goal_yaw - heading)
        self._at_goal = (
            self._dist_to_goal < self._near_goal_threshold
            and abs(self._yaw_err) < self._near_goal_yaw_threshold
        )

        self._command = np.array(
            [dx_b, dy_b, math.cos(self._yaw_err), math.sin(self._yaw_err)], dtype=np.float32
        )

    def _publish_goal_reached(self) -> None:
        if self._published_goal_reached != self._at_goal:
            self._goal_reached_pub.publish(Bool(data=self._at_goal))
            self._published_goal_reached = self._at_goal

    # ------------------------------------------------------------------ #
    # accessors
    # ------------------------------------------------------------------ #
    def has_data(self) -> bool:
        # Non-blocking: the multi policy can run on another command with no goal
        # set, so this never gates the control loop.
        return True

    def has_goal(self) -> bool:
        """True once a goal and a recent robot pose inside its frame are known."""
        if self._goal_xy is None or self._pose_stamp is None:
            return False
        age = (self._node.get_clock().now() - self._pose_stamp).nanoseconds / 1e9
        return age <= self._max_pose_age

    def last_command_time(self) -> Optional[Time]:
        """Node-clock time of the last goal, or None."""
        return self._last_command_time

    def get_command(self) -> np.ndarray:
        return self._command

    def is_at_goal(self) -> bool:
        return self._at_goal

    def get_distance_to_goal(self) -> float:
        return self._dist_to_goal
