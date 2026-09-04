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
    parity (footstep 0, the first touchdown after a plan is received, is the left
    foot). ``target_*`` are absolute (world-referenced) height and tilt -- zero on
    flat ground -- and ``delta_yaw`` is the footstep heading relative to the robot.

    Input: a ``nav_msgs/Path`` on ``footstep.topic`` whose poses are the ordered
    footstep targets in ``footstep.frame`` (odom by default); consecutive poses
    alternate feet. The plan is anchored to the gait clock on receipt, so the
    observation walks through it as the robot steps. Reaching the end of the plan
    holds the last footstep (reads as standing on it).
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

        self._tf_buffer = Buffer(node=node)

        # Plan in the world frame: (M, 6) [x, y, z, roll, pitch, yaw]. None while
        # no plan is set. ``_plan_base`` is the gait step index footstep 0 lands on.
        self._plan: Optional[np.ndarray] = None
        self._plan_base = 0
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

    def update(self, step: int) -> None:
        """Rebuild the command observation for the next footsteps from ``step``."""
        if self._plan is None or self._pose is None:
            self._command = np.zeros(self._num_observations * OBS_PER_FOOTSTEP, dtype=np.float32)
            return

        position, heading = self._pose[:2], float(self._pose[2])
        cos_h, sin_h = math.cos(heading), math.sin(heading)

        obs = np.zeros((self._num_observations, OBS_PER_FOOTSTEP), dtype=np.float32)
        for i in range(self._num_observations):
            global_step = step + i
            plan_index = int(np.clip(global_step - self._plan_base, 0, len(self._plan) - 1))
            target = self._plan[plan_index]
            dx = target[0] - position[0]
            dy = target[1] - position[1]
            delta_yaw = _wrap_to_pi(float(target[5]) - heading)
            obs[i] = [
                self._foot_sign(global_step),
                cos_h * dx + sin_h * dy,
                -sin_h * dx + cos_h * dy,
                target[2],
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
