import math
from typing import Optional

import numpy as np
from bitbots_tf_buffer import Buffer
from nav_msgs.msg import Path
from rclpy.time import Time
from transforms3d.euler import quat2euler

from bitbots_rl_motion.handlers import Handler

# Per footstep in the observation: which foot (+1 left / -1 right), the target
# position in the robot's ground-projected base frame, the target roll/pitch, and
# the target yaw as a continuous (cos, sin) pair. Mirrors mjlab OBS_PER_FOOTSTEP.
OBS_PER_FOOTSTEP = 8


def _wrap_to_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _heading_from_quat_xyzw(x: float, y: float, z: float, w: float) -> float:
    """Yaw of the body forward axis (mjlab ``heading_w`` convention)."""
    fwd_x = 1.0 - 2.0 * (y * y + z * z)
    fwd_y = 2.0 * (x * y + z * w)
    return math.atan2(fwd_y, fwd_x)


class FootstepHandler(Handler):
    """Builds the multi-command policy's footstep command from a footstep plan.

    The command is the next ``num_observations`` footsteps, each in the robot's
    ground-projected base frame (mirrors mjlab's :class:`FootstepCommand`):

        [foot_sign, dx_b, dy_b, target_z, target_roll, target_pitch,
         cos(delta_yaw), sin(delta_yaw)]  x num_observations

    ``foot_sign`` is +1 for the left foot and -1 for the right, alternating with
    the footstep index; which foot lands footstep ``k`` follows the gait clock
    parity. ``delta_yaw`` is the footstep heading relative to the robot.

    Input: a ``nav_msgs/Path`` on ``footstep.topic`` whose poses are the ordered
    **stance frames** (the centerline pose the robot walks through, one per
    touchdown) in ``footstep.frame`` (odom by default). The per-foot rest offset
    (the foot's resting pose relative to that stance frame -- a forward offset, a
    lateral half stance width toward the foot's side, and a resting height) is
    added *here*, chosen from the gait-clock parity, exactly as in training. This
    is what keeps the ``foot_sign`` the policy sees and the side the target sits on
    in agreement -- the sender does not, and cannot, know the gait phase, so it
    must not bake the left/right offset in itself. The plan is anchored to the gait
    clock on receipt, so the observation walks through it as the robot steps;
    reaching the end holds the last footstep (reads as standing on it).
    """

    def __init__(self, node):
        self._node = node

        self._frame = str(node.declare_parameter("footstep.frame", "odom").value)
        self._base_frame = str(node.declare_parameter("footstep.base_frame", "base_link").value)
        topic = str(node.declare_parameter("footstep.topic", "footstep_plan").value)
        self._num_observations = int(node.declare_parameter("footstep.num_observations", 4).value)
        self._frequency = float(node.declare_parameter("footstep.frequency", 1.75).value)
        self._max_pose_age = float(node.declare_parameter("footstep.max_pose_age", 0.5).value)
        assert self._num_observations > 0, "footstep.num_observations must be positive"

        # Foot resting pose relative to the stance frame, from the training home
        # keyframe: a forward offset, a lateral half stance width (added toward the
        # active foot's side) and a resting height. The stance frame in the plan is
        # the centerline; the foot target is this offset added to it.
        self._rest_forward = float(node.declare_parameter("footstep.rest_forward", 0.0706).value)
        self._rest_half_width = float(node.declare_parameter("footstep.rest_half_width", 0.0815).value)
        self._rest_height = float(node.declare_parameter("footstep.rest_height", 0.0091).value)

        self._tf_buffer = Buffer(node=node)

        # Plan in the world frame: (M, 6) [x, y, z, roll, pitch, yaw]. None while
        # no plan is set. ``_plan_base`` is the gait step index footstep 0 lands on,
        # and ``_plan_anchor`` is the robot's stance frame at receipt (the implicit
        # footstep -1 the first plan step is measured against).
        self._plan: Optional[np.ndarray] = None
        self._plan_base = 0
        self._plan_anchor: Optional[np.ndarray] = None
        # Receipt time (node clock) of the last non-empty plan, for "last command
        # wins". None while no plan is set.
        self._last_command_time: Optional[Time] = None

        # Robot base pose in self._frame, refreshed from tf at the control rate.
        self._pose: Optional[np.ndarray] = None  # (3,) [x, y, heading]
        self._pose_stamp: Optional[Time] = None

        self._command = np.zeros(self._num_observations * OBS_PER_FOOTSTEP, dtype=np.float32)

        node.create_subscription(Path, topic, self._plan_callback, 1)
        node.create_timer(node.get_parameter("phase.control_dt").value, self._update_pose)

    # ------------------------------------------------------------------ #
    # plan input
    # ------------------------------------------------------------------ #
    def _plan_callback(self, msg: Path) -> None:
        if not msg.poses:
            if self._plan is not None:
                self._node.get_logger().info("Received an empty footstep plan, clearing it.")
            self._plan = None
            self._last_command_time = None
            return

        rows = []
        for p in msg.poses:
            q = p.pose.orientation
            roll, pitch, yaw = quat2euler([q.w, q.x, q.y, q.z], axes="sxyz")
            rows.append([p.pose.position.x, p.pose.position.y, p.pose.position.z, roll, pitch, yaw])
        plan = np.array(rows, dtype=np.float64)

        frame = msg.header.frame_id or self._frame
        if frame != self._frame:
            transformed = self._transform_plan(plan, frame, msg.header.stamp)
            if transformed is None:
                return  # Keep the previous plan rather than following a wrong one.
            plan = transformed

        self._plan = plan
        # Footstep 0 is the next touchdown: anchor it on the current gait step.
        self._plan_base = self._node.gait_step()
        # Remember the robot's stance at receipt (footstep -1), so the first plan
        # step is measured against where the robot actually starts.
        if self._pose is not None:
            self._plan_anchor = np.array([self._pose[0], self._pose[1], 0.0, 0.0, 0.0, self._pose[2]])
        else:
            self._plan_anchor = np.zeros(6)
        self._last_command_time = self._node.get_clock().now()

    def _transform_plan(self, plan: np.ndarray, frame: str, stamp) -> Optional[np.ndarray]:
        try:
            transform = self._tf_buffer.lookup_transform(self._frame, frame, Time.from_msg(stamp))
        except Exception:
            try:
                transform = self._tf_buffer.lookup_transform(self._frame, frame, Time())
            except Exception as e:
                self._node.get_logger().warning(
                    f"Could not transform the footstep plan from {frame} to {self._frame}: {e}",
                    throttle_duration_sec=1.0,
                )
                return None
        t = transform.transform.translation
        r = transform.transform.rotation
        yaw = _heading_from_quat_xyzw(r.x, r.y, r.z, r.w)
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        out = plan.copy()
        out[:, 0] = cos_yaw * plan[:, 0] - sin_yaw * plan[:, 1] + t.x
        out[:, 1] = sin_yaw * plan[:, 0] + cos_yaw * plan[:, 1] + t.y
        out[:, 2] = plan[:, 2] + t.z
        out[:, 5] = np.array([_wrap_to_pi(v + yaw) for v in plan[:, 5]])
        return out

    def clear_plan(self) -> None:
        self._plan = None
        self._last_command_time = None

    # ------------------------------------------------------------------ #
    # per-step update
    # ------------------------------------------------------------------ #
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

    @staticmethod
    def _foot_sign(step: int) -> float:
        """+1 (left) on even footsteps, -1 (right) on odd ones.

        Matches mjlab: with feet ``(r_foot @ offset 0.0, l_foot @ offset 0.5)``
        the even-indexed footstep lands the left foot and the odd one the right.
        """
        return 1.0 if step % 2 == 0 else -1.0

    def _stance(self, local_index: int) -> np.ndarray:
        """Plan stance frame at ``local_index`` (0-based); ``-1`` is the anchor.

        Indices past the end repeat the last stance (reads as standing on the goal);
        ``-1`` returns the robot's stance at plan receipt (the implicit footstep the
        first plan step is measured against).
        """
        assert self._plan is not None
        if local_index < 0:
            return self._plan_anchor if self._plan_anchor is not None else np.zeros(6)
        return self._plan[min(local_index, len(self._plan) - 1)]

    def update(self, step: int) -> None:
        """Rebuild the command observation for the next footsteps from ``step``.

        The plan is re-grounded on the robot's current base pose every step (an
        approximation of the training-time support-foot re-grounding): the footstep
        the support foot stands on is placed at the robot, and the upcoming
        footsteps are chained onto it using the plan's shape. This keeps the
        observed targets ~one step ahead of where the robot actually is, so a robot
        that lags (or leads) the free-running gait clock never sees targets drift
        far away and out of the training distribution.
        """
        if self._plan is None or self._pose is None:
            self._command = np.zeros(self._num_observations * OBS_PER_FOOTSTEP, dtype=np.float32)
            return

        position, heading = self._pose[:2], float(self._pose[2])
        cos_h, sin_h = math.cos(heading), math.sin(heading)

        # The footstep the support foot currently stands on, re-grounded onto the
        # robot's base: the upcoming footsteps are chained relative to it.
        base_index = step - self._plan_base
        support = self._stance(base_index - 1)
        support_yaw = float(support[5])
        cos_sp, sin_sp = math.cos(support_yaw), math.sin(support_yaw)

        obs = np.zeros((self._num_observations, OBS_PER_FOOTSTEP), dtype=np.float32)
        for i in range(self._num_observations):
            global_step = step + i
            foot_sign = self._foot_sign(global_step)
            target = self._stance(base_index + i)

            # Stance frame of this footstep relative to the support footstep, then
            # anchored on the robot's current base pose.
            dxw = target[0] - support[0]
            dyw = target[1] - support[1]
            rel_x = cos_sp * dxw + sin_sp * dyw
            rel_y = -sin_sp * dxw + cos_sp * dyw
            stance_x = position[0] + cos_h * rel_x - sin_h * rel_y
            stance_y = position[1] + sin_h * rel_x + cos_h * rel_y
            stance_yaw = _wrap_to_pi(heading + _wrap_to_pi(float(target[5]) - support_yaw))

            # Foot target = re-grounded stance frame with the per-foot rest offset;
            # height and tilt stay ground-referenced (taken from the plan directly).
            cos_s, sin_s = math.cos(stance_yaw), math.sin(stance_yaw)
            rest_lateral = foot_sign * self._rest_half_width
            foot_x = stance_x + cos_s * self._rest_forward - sin_s * rest_lateral
            foot_y = stance_y + sin_s * self._rest_forward + cos_s * rest_lateral
            foot_z = float(target[2]) + self._rest_height

            dx = foot_x - position[0]
            dy = foot_y - position[1]
            delta_yaw = _wrap_to_pi(stance_yaw - heading)
            obs[i] = [
                foot_sign,
                cos_h * dx + sin_h * dy,
                -sin_h * dx + cos_h * dy,
                foot_z,
                target[3],
                target[4],
                math.cos(delta_yaw),
                math.sin(delta_yaw),
            ]
        self._command = obs.reshape(-1)

    # ------------------------------------------------------------------ #
    # accessors
    # ------------------------------------------------------------------ #
    def has_data(self) -> bool:
        # Non-blocking: the policy can run on another command with no plan set.
        return True

    def has_plan(self) -> bool:
        """True once a plan and a recent robot pose inside its frame are known."""
        if self._plan is None or self._pose_stamp is None:
            return False
        age = (self._node.get_clock().now() - self._pose_stamp).nanoseconds / 1e9
        return age <= self._max_pose_age

    def last_command_time(self) -> Optional[Time]:
        """Node-clock time of the last non-empty plan, or None."""
        return self._last_command_time

    def get_command(self) -> np.ndarray:
        return self._command
