import math
from typing import Optional

import numpy as np
import tf2_geometry_msgs  # noqa: F401 - registers PoseStamped transform support
import tf2_ros
from bitbots_tf_buffer import Buffer
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.time import Time

from bitbots_msgs.action import Kick
from bitbots_rl_motion.handlers import Handler


def _wrap_to_pi(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def _heading_from_quat_xyzw(x: float, y: float, z: float, w: float) -> float:
    """Yaw of the body forward axis (mjlab ``heading_w`` convention)."""
    fwd_x = 1.0 - 2.0 * (y * y + z * z)
    fwd_y = 2.0 * (x * y + z * w)
    return math.atan2(fwd_y, fwd_x)


class MultiKickHandler(Handler):
    """Builds the multi-command policy's kick command from the bitbots world.

    The kick observation is split in two, matching mjlab's :class:`KickCommand`:

      * the 3-D *command* block ``[cos(dir_err), sin(dir_err), strength]`` -- the
        target kick direction (relative to the robot heading) and strength
        (:meth:`get_command`);
      * the 4-D *sensed* ball state ``[ball_x_b, ball_y_b, ball_vx_b, ball_vy_b]``
        in the robot base frame, a separate delayed observation term
        (:meth:`get_ball_state`).

    The policy walks to the ball and kicks it toward the commanded direction on
    its own, so no velocity warm-start is needed (unlike the standalone
    :class:`SoccerCommandHandler`).

    ROS wiring (same interface as the standalone kick node):
      * the kick is triggered by the ``rl_kick`` action (``bitbots_msgs/Kick``).
        The goal's ``(x, y)`` is the kick direction in the body frame at receipt
        (heading = ``atan2(y, x)``), anchored into ``odom`` so it stays world-fixed
        while the robot turns during the approach; ``strength`` is the target ball
        speed; ``timeout`` bounds how long the kick command stays active.
      * the ball comes from ``ball_position_relative_filtered``. Its world velocity
        is finite-differenced in ``odom`` and rotated back into the base frame.
    """

    def __init__(self, node):
        self._node = node

        self._default_kick_timeout = float(node.declare_parameter("kick.timeout", 8.0).value)
        self._vel_smoothing = float(node.declare_parameter("kick.vel_smoothing", 0.5).value)
        self._odom_frame = str(node.declare_parameter("kick.odom_frame", "odom").value)
        self._base_frame = str(node.declare_parameter("kick.base_frame", "base_link").value)

        self._tf_buffer = Buffer(node=self._node)

        self._ball_pose: Optional[PoseWithCovarianceStamped] = None

        # kick state: set by the action (its own thread), read by the control loop
        self._wait_for_controllable = False
        self._kick_active = False
        self._kick_abort_requested = False

        self._strength = 0.0
        self._kick_dir_body = 0.0  # requested heading in the body frame at receipt
        self._kick_dir_odom: Optional[float] = None  # anchored heading in odom
        # Receipt time (node clock) of the last kick that armed, for "last command
        # wins". Only meaningful while the kick is active.
        self._last_command_time: Optional[Time] = None

        # Derived observation state, rebuilt every update().
        self._ball_pos_b = np.zeros(2, dtype=np.float32)
        self._ball_vel_b = np.zeros(2, dtype=np.float32)
        self._dir_err = 0.0

        # World-frame ball tracking for the finite-difference velocity.
        self._prev_ball_w: Optional[np.ndarray] = None
        self._prev_ball_stamp: Optional[Time] = None
        self._ball_vel_w = np.zeros(2, dtype=np.float32)

        self._node.create_subscription(
            PoseWithCovarianceStamped, "ball_position_relative_filtered", self._ball_callback, 1
        )

        self._kick_action_server = ActionServer(
            self._node,
            Kick,
            "rl_kick",
            execute_callback=self._execute_kick,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )

        # The command is refreshed on its own timer so it is available whenever the
        # control loop reads it.
        node.create_timer(node.get_parameter("phase.control_dt").value, self.update)

    # ------------------------------------------------------------------ #
    # subscriptions
    # ------------------------------------------------------------------ #
    def _ball_callback(self, msg: PoseWithCovarianceStamped) -> None:
        self._ball_pose = msg

    def _ball_pos_world(self) -> Optional[np.ndarray]:
        if self._ball_pose is None:
            return None
        pose_stamped = PoseStamped()
        pose_stamped.header.frame_id = self._ball_pose.header.frame_id
        pose_stamped.header.stamp = Time(seconds=0).to_msg()
        pose_stamped.pose = self._ball_pose.pose.pose
        try:
            transformed = self._tf_buffer.transform(
                pose_stamped, self._odom_frame, timeout=Duration(seconds=0.1)
            )
            return np.array([transformed.pose.position.x, transformed.pose.position.y], dtype=np.float32)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self._node.get_logger().warn(
                f"Ball TF transform to {self._odom_frame} failed: {e}", throttle_duration_sec=1.0
            )
            return None

    def has_data(self) -> bool:
        # Non-blocking: without a ball/command the kick block just reads zeros, so
        # the policy can run on another command type.
        return True

    # ------------------------------------------------------------------ #
    # kick action
    # ------------------------------------------------------------------ #
    def _goal_callback(self, goal_request) -> GoalResponse:
        if self._kick_active or self._wait_for_controllable:
            self._node.get_logger().warning("A kick is already active; rejecting new kick goal.")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _robot_yaw_odom(self, timeout_s: float) -> Optional[float]:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._odom_frame, self._base_frame, Time(), Duration(seconds=timeout_s)
            )
        except Exception as e:
            self._node.get_logger().warning(f"Could not look up robot yaw in odom: {e}", throttle_duration_sec=1.0)
            return None
        q = tf.transform.rotation
        return _heading_from_quat_xyzw(q.x, q.y, q.z, q.w)

    def _execute_kick(self, goal_handle):
        goal = goal_handle.request
        timeout = float(goal.timeout) if goal.timeout > 0.0 else self._default_kick_timeout

        self._kick_dir_body = math.atan2(float(goal.y), float(goal.x))
        self._strength = float(goal.strength)

        # Wait until the robot is controllable before arming the kick.
        self._wait_for_controllable = True
        while self._wait_for_controllable:
            if goal_handle.is_cancel_requested:
                self._wait_for_controllable = False
                goal_handle.canceled()
                result = Kick.Result()
                result.result = Kick.Result.ABORTED
                return result
            if self._node._robot_state_handler.is_walkable():
                self._wait_for_controllable = False
            else:
                self._node.get_logger().warn("Waiting for robot to be controllable before starting kick...")
                self._node.get_clock().sleep_for(Duration(seconds=0.02))

        # Anchor the body-frame heading into odom so it stays world-fixed.
        anchor_yaw = self._robot_yaw_odom(timeout_s=0.1)
        if anchor_yaw is None:
            self._node.get_logger().warning("Could not anchor kick to odom; aborting")
            goal_handle.abort()
            result = Kick.Result()
            result.result = Kick.Result.ABORTED
            return result
        self._kick_dir_odom = _wrap_to_pi(anchor_yaw + self._kick_dir_body)
        self._kick_abort_requested = False

        self._last_command_time = self._node.get_clock().now()
        self._kick_active = True
        self._node.get_logger().info(
            f"Kick started: dir={math.degrees(self._kick_dir_body):.1f} deg (body), "
            f"strength={self._strength:.2f}, timeout={timeout:.2f} s"
        )

        end = self._node.get_clock().now() + Duration(seconds=timeout)
        feedback = Kick.Feedback()
        result = Kick.Result()
        while self._node.get_clock().now() < end:
            if goal_handle.is_cancel_requested:
                self._kick_active = False
                goal_handle.canceled()
                self._node.get_logger().info("Kick canceled.")
                result.result = Kick.Result.ABORTED
                return result
            if self._kick_abort_requested:
                self._kick_active = False
                goal_handle.abort()
                self._node.get_logger().warning("Kick aborted.")
                result.result = Kick.Result.ABORTED
                return result
            remaining = (end - self._node.get_clock().now()).nanoseconds / 1e9
            feedback.time_remaining = max(0.0, remaining)
            goal_handle.publish_feedback(feedback)
            self._node.get_clock().sleep_for(Duration(seconds=0.05))

        self._kick_active = False
        goal_handle.succeed()
        result.result = Kick.Result.SUCCESS
        self._node.get_logger().info("Kick finished.")
        return result

    def is_kick_active(self) -> bool:
        """True while an ``rl_kick`` goal is armed and running."""
        return self._kick_active

    def last_command_time(self) -> Optional[Time]:
        """Node-clock time the current kick armed, or None."""
        return self._last_command_time

    # ------------------------------------------------------------------ #
    # per-step command construction
    # ------------------------------------------------------------------ #
    def update(self) -> None:
        ball_w = self._ball_pos_world()
        now = self._node.get_clock().now()

        # Finite-difference the world ball velocity, lightly smoothed.
        if ball_w is not None:
            if self._prev_ball_w is not None and self._prev_ball_stamp is not None:
                dt = (now - self._prev_ball_stamp).nanoseconds / 1e9
                if dt > 1e-4:
                    inst = (ball_w - self._prev_ball_w) / dt
                    a = self._vel_smoothing
                    self._ball_vel_w = (a * self._ball_vel_w + (1.0 - a) * inst).astype(np.float32)
            self._prev_ball_w = ball_w
            self._prev_ball_stamp = now

        # Robot pose in odom.
        try:
            tf = self._tf_buffer.lookup_transform(self._odom_frame, self._base_frame, Time())
        except Exception:
            return
        base_xy = np.array([tf.transform.translation.x, tf.transform.translation.y], dtype=np.float32)
        q = tf.transform.rotation
        yaw = _heading_from_quat_xyzw(q.x, q.y, q.z, q.w)
        cos_h, sin_h = math.cos(yaw), math.sin(yaw)

        if ball_w is not None:
            delta = ball_w - base_xy
            self._ball_pos_b = np.array(
                [cos_h * delta[0] + sin_h * delta[1], -sin_h * delta[0] + cos_h * delta[1]],
                dtype=np.float32,
            )
            self._ball_vel_b = np.array(
                [
                    cos_h * self._ball_vel_w[0] + sin_h * self._ball_vel_w[1],
                    -sin_h * self._ball_vel_w[0] + cos_h * self._ball_vel_w[1],
                ],
                dtype=np.float32,
            )
        elif self._kick_active:
            # The kick needs the ball; without it, abort rather than aim at a stale
            # or zero position.
            self._kick_abort_requested = True

        if self._kick_dir_odom is not None:
            self._dir_err = _wrap_to_pi(self._kick_dir_odom - yaw)

    def get_command(self) -> np.ndarray:
        """3-D kick command block [cos(dir_err), sin(dir_err), strength].

        The commanded kick direction (relative to the robot heading) and strength.
        Zeros when no kick is active. The ball position/velocity are NOT part of
        the command -- they are a sensed quantity, reported by
        :meth:`get_ball_state`.
        """
        if not self._kick_active:
            return np.zeros(3, dtype=np.float32)
        return np.array(
            [math.cos(self._dir_err), math.sin(self._dir_err), self._strength],
            dtype=np.float32,
        )

    def get_ball_state(self) -> np.ndarray:
        """4-D sensed ball state [ball_x_b, ball_y_b, ball_vx_b, ball_vy_b].

        Ball position and velocity in the robot base frame -- a separate, delayed
        observation term in training (the ball is seen by a camera, not commanded).
        Zeros when no kick is active, matching the training-time masking off the
        kick command.
        """
        if not self._kick_active:
            return np.zeros(4, dtype=np.float32)
        return np.array(
            [self._ball_pos_b[0], self._ball_pos_b[1], self._ball_vel_b[0], self._ball_vel_b[1]],
            dtype=np.float32,
        )
