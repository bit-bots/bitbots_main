"""Repeatable command-sequence experiments for the multi-command policy.

Assumes the simulation and the ``mjlab_multi_command_node`` are already running.
Each episode:

  1. resets the robot to the origin (``/reset_robot``), reinitializes localization
     at ``(0, 0, 0)`` by publishing a pose estimate on ``initialpose``, and parks
     the ball out of the way,
  2. holds the *stand* command for a moment,
  3. activates a randomly chosen command type with randomized parameters drawn
     from ranges resembling the training command sampling (for a kick the ball is
     placed at a random position in front of the robot, otherwise it stays parked),
  4. optionally switches to a different random command type halfway through
     (the commands run back-to-back, with no stand in between),
  5. stands once at the end, then resets the robot, localization and ball again.

The head behavior is put into a fixed head mode (SEARCH_FRONT by default) for the
whole run.

Everything is configurable through ROS parameters (see ``_declare_params``); run
with e.g.::

    ros2 run bitbots_rl_motion multi_command_experiment --ros-args \
        -p num_episodes:=10 -p seed:=1 -p command_duration:=10.0

The command interfaces match the runner: velocity/stand on ``cmd_vel``, the path
command by sending a goal to the running path planner (its ``goal_pose`` input,
which produces the ``path`` the runner follows), the goal-pose command on the
runner's own goal topic, a footstep plan on ``footstep_plan`` and the kick on the
``rl_kick`` action.
"""

import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Empty

from bitbots_msgs.action import Kick
from bitbots_msgs.msg import HeadMode
from bitbots_msgs.srv import MoveBall

# Command types this script can activate (stand is used only for the intro).
COMMAND_TYPES = ("velocity", "path", "goal_pose", "kick") # "footstep",


def _yaw_to_quat(yaw: float):
    """(x, y, z, w) quaternion for a rotation about z."""
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


class MultiCommandExperiment(Node):
    def __init__(self):
        super().__init__("multi_command_experiment")
        self._declare_params()
        p = self.get_parameter

        self._num_episodes = int(p("num_episodes").value)
        self._settle_duration = float(p("settle_duration").value)
        self._stand_duration = float(p("stand_duration").value)
        self._command_duration = float(p("command_duration").value)
        self._switch = bool(p("switch").value)
        self._command_frame = str(p("command_frame").value)
        self._stream_rate = float(p("stream_rate").value)
        self._command_types = list(p("command_types").value)
        self._goal_radius_range = tuple(p("goal_radius_range").value)
        self._footstep_count = int(p("footstep_count").value)
        self._footstep_stride = float(p("footstep_stride").value)
        self._vel_x_range = tuple(p("vel_x_range").value)
        self._vel_y_range = tuple(p("vel_y_range").value)
        self._vel_yaw_range = tuple(p("vel_yaw_range").value)
        self._kick_strength_range = tuple(p("kick_strength_range").value)
        self._end_stand_duration = float(p("end_command_stand_duration").value)
        self._ball_distance_range = tuple(p("ball_distance_range").value)
        self._ball_placement_cone = math.radians(float(p("ball_placement_cone_deg").value))
        self._ball_park = tuple(p("ball_park_position").value)
        self._head_mode = int(p("head_mode").value)

        self._rng = np.random.default_rng(int(p("seed").value))

        # Publishers for the command interfaces. The path command publishes a goal
        # to the running path planner (on the planner's goal_pose topic); the
        # planner plans the path the runner then follows. The goal_pose command
        # publishes to the runner's own (distinct) goal topic.
        self._cmd_vel_pub = self.create_publisher(Twist, str(p("cmd_vel_topic").value), 10)
        self._path_goal_pub = self.create_publisher(PoseStamped, str(p("path_goal_topic").value), 1)
        self._goal_pub = self.create_publisher(PoseStamped, str(p("goal_pose_topic").value), 1)
        self._footstep_pub = self.create_publisher(Path, str(p("footstep_topic").value), 1)

        # Localization is reinitialized by publishing a pose estimate to the topic
        # its filter listens on (the same path RViz's "2D Pose Estimate" uses),
        # which triggers a full POSE reset -- no dependency on the localization
        # package's service interface.
        self._initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, str(p("initialpose_topic").value), 1)
        # Tells the head behavior what to do (SEARCH_FRONT = 5 by default).
        self._head_mode_pub = self.create_publisher(HeadMode, str(p("head_mode_topic").value), 1)
        # Service / action clients.
        self._reset_robot_client = self.create_client(Empty, str(p("reset_robot_service").value))
        self._reset_ball_client = self.create_client(Empty, str(p("reset_ball_service").value))
        self._move_ball_client = self.create_client(MoveBall, str(p("move_ball_service").value))
        self._kick_client = ActionClient(self, Kick, str(p("kick_action").value))

        # Currently streamed twist (velocity or stand), published by a timer so a
        # velocity command keeps arriving at the runner like a real teleop source.
        self._active_twist: Twist | None = None
        self.create_timer(1.0 / max(self._stream_rate, 1.0), self._stream_twist)

        self._kick_goal_handle = None

    def _declare_params(self) -> None:
        self.declare_parameter("num_episodes", 10)
        self.declare_parameter("seed", 0)
        self.declare_parameter("settle_duration", 1.0)  # wait after a reset [s]
        self.declare_parameter("stand_duration", 1.0)  # hold stand at the start [s]
        self.declare_parameter("command_duration", 10.0)  # total command phase [s]
        self.declare_parameter("switch", True)  # switch command type halfway
        self.declare_parameter("command_frame", "map")  # frame for path/goal/footstep
        self.declare_parameter("stream_rate", 20.0)  # cmd_vel publish rate [Hz]
        self.declare_parameter("command_types", list(COMMAND_TYPES))
        self.declare_parameter("goal_radius_range", [0.5, 3.0])  # goal distance [m]
        self.declare_parameter("footstep_count", 8)
        self.declare_parameter("footstep_stride", 0.12)  # forward step length [m]
        self.declare_parameter("vel_x_range", [-0.5, 0.8])
        self.declare_parameter("vel_y_range", [-0.4, 0.4])
        self.declare_parameter("vel_yaw_range", [-math.pi, math.pi])
        self.declare_parameter("kick_strength_range", [1.0, 5.0])
        self.declare_parameter("end_command_stand_duration", 1.5)  # stand after each command [s]
        # Ball placement.
        self.declare_parameter("ball_distance_range", [0.3, 1.2])  # kick ball distance in front [m]
        self.declare_parameter("ball_placement_cone_deg", 30.0)  # +/- fan around the forward axis
        self.declare_parameter("ball_park_position", [5.0, 5.0])  # where the ball is moved when idle [m]
        self.declare_parameter("head_mode", HeadMode.SEARCH_FIELD_FEATURES)  # head mode set at start
        # Interface names.
        self.declare_parameter("cmd_vel_topic", "cmd_vel")
        # The path command sends a goal to the path planner (its goal_pose input);
        # the goal_pose command goes to the runner's own distinct goal topic.
        self.declare_parameter("path_goal_topic", "goal_pose")
        self.declare_parameter("goal_pose_topic", "goal_pose_command")
        self.declare_parameter("footstep_topic", "footstep_plan")
        self.declare_parameter("kick_action", "rl_kick")
        self.declare_parameter("head_mode_topic", "head_mode")
        self.declare_parameter("reset_robot_service", "/reset_robot")
        self.declare_parameter("reset_ball_service", "/reset_ball")
        self.declare_parameter("move_ball_service", "/move_ball")
        self.declare_parameter("initialpose_topic", "initialpose")

    # ------------------------------------------------------------------ #
    # helpers
    # ------------------------------------------------------------------ #
    def _sleep(self, seconds: float) -> None:
        """Sleep ``seconds`` of ROS time while the executor keeps spinning."""
        end = self.get_clock().now() + Duration(seconds=seconds)
        while rclpy.ok() and self.get_clock().now() < end:
            time.sleep(0.01)

    def _stream_twist(self) -> None:
        if self._active_twist is not None:
            self._cmd_vel_pub.publish(self._active_twist)

    def _uniform(self, low: float, high: float) -> float:
        return float(self._rng.uniform(low, high))

    def _header(self):
        ps = PoseStamped()
        ps.header.frame_id = self._command_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        return ps.header

    # ------------------------------------------------------------------ #
    # command activation
    # ------------------------------------------------------------------ #
    def _stop_all(self) -> None:
        """Stop streaming a twist and cancel any running kick."""
        self._active_twist = None
        self._cancel_kick()

    def _set_stand(self) -> None:
        self._cancel_kick()
        twist = Twist()
        twist.angular.x = 1.0  # non-x/y/yaw component -> stand request in the runner
        self._active_twist = twist

    # ------------------------------------------------------------------ #
    # ball placement
    # ------------------------------------------------------------------ #
    def _place_ball(self, x: float, y: float) -> None:
        """Place the ball at world ``(x, y)``.

        The ball's home is the world origin, so it is first reset there (a known
        reference, also undoing wherever a previous kick left it) and then moved by
        the absolute offset. The reset and the move both run inside the sim loop;
        a short wait in between guarantees the reset lands first.
        """
        if self._reset_ball_client.wait_for_service(timeout_sec=3.0):
            self._reset_ball_client.call_async(Empty.Request())
        else:
            self.get_logger().warn("reset_ball service unavailable.")
            return
        self._sleep(0.1)
        if self._move_ball_client.wait_for_service(timeout_sec=3.0):
            self._move_ball_client.call_async(MoveBall.Request(offset=Vector3(x=float(x), y=float(y), z=0.0)))
        else:
            self.get_logger().warn("move_ball service unavailable.")

    def _park_ball(self) -> None:
        """Move the ball out of the way (used for every non-kick command)."""
        self._place_ball(*self._ball_park)

    def _place_ball_for_kick(self) -> None:
        """Random ball position in front of the robot (which starts facing +x)."""
        distance = self._uniform(*self._ball_distance_range)
        bearing = self._uniform(-self._ball_placement_cone, self._ball_placement_cone)
        self._place_ball(distance * math.cos(bearing), distance * math.sin(bearing))

    def activate(self, command_type: str) -> str:
        """Activate a command type with randomized parameters; return a description."""
        self._stop_all()
        # Place the ball for the kick, otherwise move it out of the way.
        if command_type == "kick":
            self._place_ball_for_kick()
        else:
            self._park_ball()
        if command_type == "velocity":
            vx = self._uniform(*self._vel_x_range)
            vy = self._uniform(*self._vel_y_range)
            wz = self._uniform(*self._vel_yaw_range)
            twist = Twist()
            twist.linear.x, twist.linear.y, twist.angular.z = vx, vy, wz
            self._active_twist = twist
            return f"velocity vx={vx:.2f} vy={vy:.2f} wz={wz:.2f}"
        if command_type == "goal_pose":
            return self._activate_goal_pose()
        if command_type == "path":
            return self._activate_path()
        if command_type == "footstep":
            return self._activate_footstep()
        if command_type == "kick":
            return self._activate_kick()
        self.get_logger().warn(f"Unknown command type '{command_type}', standing instead.")
        self._set_stand()
        return "stand (fallback)"

    def _sample_pose(self) -> tuple[float, float, float]:
        """A random (x, y, yaw) in the command frame, around the origin."""
        radius = self._uniform(*self._goal_radius_range)
        bearing = self._uniform(-math.pi, math.pi)
        yaw = self._uniform(-math.pi, math.pi)
        return radius * math.cos(bearing), radius * math.sin(bearing), yaw

    def _goal_pose_msg(self, x: float, y: float, yaw: float) -> PoseStamped:
        msg = PoseStamped()
        msg.header = self._header()
        msg.pose.position.x, msg.pose.position.y = x, y
        qx, qy, qz, qw = _yaw_to_quat(yaw)
        msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
        msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
        return msg

    def _activate_goal_pose(self) -> str:
        x, y, yaw = self._sample_pose()
        self._goal_pub.publish(self._goal_pose_msg(x, y, yaw))
        return f"goal_pose x={x:.2f} y={y:.2f} yaw={yaw:.2f}"

    def _activate_path(self) -> str:
        # Hand the goal to the running path planner; it plans the path the runner
        # then follows on its "path" topic.
        x, y, yaw = self._sample_pose()
        self._path_goal_pub.publish(self._goal_pose_msg(x, y, yaw))
        return f"path (via planner) -> x={x:.2f} y={y:.2f} yaw={yaw:.2f}"

    def _activate_footstep(self) -> str:
        # Stance-frame (centerline) plan marching forward along a random heading.
        # The per-foot lateral offset is added by the runner's footstep handler
        # from the gait parity, so it must NOT be baked in here.
        heading = self._uniform(-math.pi, math.pi)
        cos_h, sin_h = math.cos(heading), math.sin(heading)
        path = Path()
        path.header = self._header()
        for k in range(self._footstep_count):
            forward = (k + 1) * self._footstep_stride
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = cos_h * forward
            pose.pose.position.y = sin_h * forward
            qx, qy, qz, qw = _yaw_to_quat(heading)
            pose.pose.orientation.x, pose.pose.orientation.y = qx, qy
            pose.pose.orientation.z, pose.pose.orientation.w = qz, qw
            path.poses.append(pose)
        self._footstep_pub.publish(path)
        return f"footstep heading={heading:.2f} ({self._footstep_count} steps)"

    def _activate_kick(self) -> str:
        heading = self._uniform(-math.pi, math.pi)  # body-frame kick direction
        strength = self._uniform(*self._kick_strength_range)
        if not self._kick_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn("rl_kick action server unavailable; standing instead.")
            self._set_stand()
            return "stand (kick unavailable)"
        goal = Kick.Goal()
        goal.x = math.cos(heading)
        goal.y = math.sin(heading)
        goal.strength = strength
        goal.timeout = self._command_duration
        future = self._kick_client.send_goal_async(goal)
        future.add_done_callback(self._kick_goal_response)
        return f"kick heading={heading:.2f} strength={strength:.2f}"

    def _kick_goal_response(self, future) -> None:
        try:
            self._kick_goal_handle = future.result()
        except Exception as e:
            self.get_logger().warn(f"Kick goal was rejected/failed: {e}")
            self._kick_goal_handle = None

    def _cancel_kick(self) -> None:
        if self._kick_goal_handle is not None:
            try:
                self._kick_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self._kick_goal_handle = None

    # ------------------------------------------------------------------ #
    # resets
    # ------------------------------------------------------------------ #
    def reset(self) -> None:
        """Reset the robot to the origin, reinit localization, and park the ball."""
        self._stop_all()
        if self._reset_robot_client.wait_for_service(timeout_sec=3.0):
            self._reset_robot_client.call_async(Empty.Request())
        else:
            self.get_logger().warn("reset_robot service unavailable.")
        # Reinitialize localization at the origin, facing +x, via a pose estimate.
        init = PoseWithCovarianceStamped()
        init.header.frame_id = self._command_frame
        init.header.stamp = self.get_clock().now().to_msg()
        init.pose.pose.orientation.w = 1.0
        self._initialpose_pub.publish(init)
        # Move the ball out from under the robot.
        self._park_ball()

    # ------------------------------------------------------------------ #
    # main experiment loop
    # ------------------------------------------------------------------ #
    def run(self) -> None:
        types = [t for t in self._command_types if t in COMMAND_TYPES]
        if not types:
            self.get_logger().error(f"No valid command_types in {self._command_types}; nothing to do.")
            return

        # Tell the head behavior what to do for the whole experiment.
        self._head_mode_pub.publish(HeadMode(head_mode=self._head_mode))

        for episode in range(self._num_episodes):
            self.get_logger().info(f"=== episode {episode + 1}/{self._num_episodes} ===")
            self.reset()
            self._sleep(self._settle_duration)

            # Stand at the beginning.
            self._set_stand()
            self.get_logger().info("command: stand (intro)")
            self._sleep(self._stand_duration)

            # First random command; optionally switch to a second one halfway. The
            # commands run back-to-back (no stand in between).
            phase = self._command_duration / (2.0 if self._switch else 1.0)
            first = str(self._rng.choice(types))
            self.get_logger().info(f"command A: {self.activate(first)}")
            self._sleep(phase)

            if self._switch:
                others = [t for t in types if t != first] or types
                second = str(self._rng.choice(others))
                self.get_logger().info(f"command B: {self.activate(second)}")
                self._sleep(phase)

            # Stand once at the end, then reset.
            self._set_stand()
            self.get_logger().info("command: stand (end)")
            self._sleep(self._end_stand_duration)

            self.reset()
            self._sleep(self._settle_duration)

        self._stop_all()
        self.get_logger().info("Experiment finished.")


def main(args=None):
    rclpy.init(args=args)
    node = MultiCommandExperiment()

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
