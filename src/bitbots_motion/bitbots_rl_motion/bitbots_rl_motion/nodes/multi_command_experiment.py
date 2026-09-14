"""Repeatable command-sequence experiments for the multi-command policy.

Assumes the simulation and the ``mjlab_multi_command_node`` are already running.
A run:

  1. resets the robot to the origin (``/reset_robot``) once at the start,
     reinitializes localization at ``(0, 0, 0)`` by publishing a pose estimate on
     ``initialpose``, and parks the ball out of the way,
  2. holds the *stand* command for a moment,
  3. then streams a continuous sequence of randomly chosen commands with
     randomized parameters drawn from ranges resembling the training command
     sampling. Each command runs for a fixed duration and is then replaced by a
     different one -- the robot is **not** reset between commands, they simply
     switch,
  4. stands once at the very end.

The next command is always sampled one step ahead, so the ball can be prepared
before a command starts: a short (configurable) look-ahead before switching to a
*kick*, the ball is placed directly in front of the robot; for every other
command the ball is parked out of the way.

The head behavior is put into a fixed head mode (SEARCH_FRONT by default) for the
whole run.

Experiments are driven off ROS time, so run the node with simulation time enabled
(``-p use_sim_time:=true``); the node warns if it is not. Everything else is
configurable through ROS parameters (see ``_declare_params``); run with e.g.::

    ros2 run bitbots_rl_motion multi_command_experiment --ros-args \
        -p use_sim_time:=true -p num_commands:=20 -p seed:=1 \
        -p command_duration:=5.0

The command interfaces match the runner: velocity/stand on ``cmd_vel``, the path
command by sending a goal to the running path planner (its ``goal_pose`` input,
which produces the ``path`` the runner follows), the goal-pose command on the
runner's own goal topic, and the kick on the ``rl_kick`` action.
"""

import math
import threading
import time

import numpy as np
import rclpy
from bitbots_tf_buffer import Buffer
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_srvs.srv import Empty

from bitbots_msgs.action import Kick
from bitbots_msgs.msg import HeadMode
from bitbots_msgs.srv import MoveBall
from transforms3d.euler import euler2quat

# Command types this script can sample (stand is also held at the intro/outro).
COMMAND_TYPES = ("velocity", "path", "goal_pose", "kick")#, "stand")




class MultiCommandExperiment(Node):
    def __init__(self):
        super().__init__("multi_command_experiment")
        self._declare_params()
        p = self.get_parameter

        self._num_commands = int(p("num_commands").value)
        self._settle_duration = float(p("settle_duration").value)
        self._stand_duration = float(p("stand_duration").value)
        self._command_duration = float(p("command_duration").value)
        self._kick_duration = float(p("kick_duration").value)
        self._ball_lookahead = float(p("ball_lookahead").value)
        self._command_frame = str(p("command_frame").value)
        self._stream_rate = float(p("stream_rate").value)
        self._command_types = list(p("command_types").value)
        self._goal_radius_range = tuple(p("goal_radius_range").value)
        self._vel_x_range = tuple(p("vel_x_range").value)
        self._vel_y_range = tuple(p("vel_y_range").value)
        self._vel_yaw_range = tuple(p("vel_yaw_range").value)
        self._velocity_hold = float(p("velocity_hold_duration").value)
        self._velocity_max_delta = float(p("velocity_max_delta").value)
        self._velocity_straight_prob = float(p("velocity_straight_prob").value)
        self._kick_strength_range = tuple(p("kick_strength_range").value)
        self._ball_distance_range = tuple(p("ball_distance_range").value)
        self._ball_placement_cone = math.radians(float(p("ball_placement_cone_deg").value))
        self._ball_park = tuple(p("ball_park_position").value)
        self._robot_base_frame = str(p("robot_base_frame").value)
        self._initial_yaw = float(p("initial_yaw").value)
        self._head_mode = int(p("head_mode").value)

        # Used to place the kick ball relative to the robot's current pose (the
        # robot is not reset between commands, so it drifts away from the origin).
        self._tf_buffer = Buffer(node=self)

        # The experiment is driven off ROS time (see ``_sleep``), so it must run
        # against simulation time. rclpy declares ``use_sim_time`` automatically.
        if not bool(p("use_sim_time").value):
            self.get_logger().warn(
                "use_sim_time is False -- the experiment expects simulation time. "
                "Start the node with '-p use_sim_time:=true' so its timing follows "
                "the simulator's clock."
            )
        else:
            self.get_logger().info("Using simulation time (use_sim_time=True).")

        self._rng = np.random.default_rng(int(p("seed").value))

        # Publishers for the command interfaces. The path command publishes a goal
        # to the running path planner (on the planner's goal_pose topic); the
        # planner plans the path the runner then follows. The goal_pose command
        # publishes to the runner's own (distinct) goal topic.
        self._cmd_vel_pub = self.create_publisher(Twist, str(p("cmd_vel_topic").value), 10)
        self._path_goal_pub = self.create_publisher(PoseStamped, str(p("path_goal_topic").value), 1)
        self._goal_pub = self.create_publisher(PoseStamped, str(p("goal_pose_topic").value), 1)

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

        # Currently streamed twist (stand or a fixed command), published by a timer
        # so a command keeps arriving at the runner like a real teleop source.
        self._active_twist: Twist | None = None
        # Active velocity profile, or None. A tuple (start_time, times, waypoints)
        # streamed by interpolation; takes precedence over ``_active_twist``.
        self._velocity_profile = None
        self.create_timer(1.0 / max(self._stream_rate, 1.0), self._stream_twist)

        self._kick_goal_handle = None

    def _declare_params(self) -> None:
        self.declare_parameter("num_commands", 500)  # number of command segments to run
        self.declare_parameter("seed", 1)
        self.declare_parameter("settle_duration", 1.0)  # wait after the initial reset [s]
        self.declare_parameter("stand_duration", 1.0)  # hold stand at the start/end [s]
        self.declare_parameter("command_duration", 5.0)  # per-command duration [s]
        self.declare_parameter("kick_duration", 3.0)  # duration of a kick command [s]
        self.declare_parameter("ball_lookahead", 1.0)  # place the ball this long before a kick starts [s]
        self.declare_parameter("command_frame", "map")  # frame for path/goal
        self.declare_parameter("stream_rate", 20.0)  # cmd_vel publish rate [Hz]
        self.declare_parameter("command_types", list(COMMAND_TYPES))
        self.declare_parameter("goal_radius_range", [0.5, 3.0])  # goal distance [m]
        self.declare_parameter("vel_x_range", [-0.5, 0.8])
        self.declare_parameter("vel_y_range", [-0.4, 0.4])
        self.declare_parameter("vel_yaw_range", [-math.pi, math.pi])
        # Velocity command profile: a new velocity target is sampled every
        # ``velocity_hold_duration`` seconds, each at most ``velocity_max_delta``
        # (combined m/s + rad/s) from the previous one, and the streamed command is
        # linearly interpolated between them. With ``velocity_straight_prob`` the
        # whole segment is instead a single constant straight-line velocity.
        self.declare_parameter("velocity_hold_duration", 2.0)  # time between velocity targets [s]
        self.declare_parameter("velocity_max_delta", 1.5)  # max step between targets (m/s + rad/s)
        self.declare_parameter("velocity_straight_prob", 0.1)  # probability of a straight-line segment
        self.declare_parameter("kick_strength_range", [1.0, 5.0])
        # Ball placement.
        self.declare_parameter("ball_distance_range", [0.5, 1.0])  # kick ball distance in front [m]
        self.declare_parameter("ball_placement_cone_deg", 0.0)  # +/- fan around the forward axis
        self.declare_parameter("ball_park_position", [5.0, 5.0])  # where the ball is moved when idle [m]
        self.declare_parameter("robot_base_frame", "base_footprint")  # frame the kick ball is placed relative to
        # Heading (about z) the localization filter is reinitialized to. The robot
        # is physically reset facing +x (identity quaternion in the sim world), but
        # the localization/map frame is rotated 180 deg relative to the sim world
        # in which the ball is placed, so the reinit heading is offset by pi to keep
        # the two consistent -- otherwise the kick ball lands on the wrong field
        # half. Set to 0.0 to disable the offset.
        self.declare_parameter("initial_yaw", math.pi)
        self.declare_parameter("head_mode", HeadMode.SEARCH_FIELD_FEATURES)  # head mode set at start
        # Interface names.
        self.declare_parameter("cmd_vel_topic", "cmd_vel")
        # The path command sends a goal to the path planner (its goal_pose input);
        # the goal_pose command goes to the runner's own distinct goal topic.
        self.declare_parameter("path_goal_topic", "goal_pose")
        self.declare_parameter("goal_pose_topic", "goal_pose_command")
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
        if self._velocity_profile is not None:
            self._cmd_vel_pub.publish(self._velocity_twist_now())
        elif self._active_twist is not None:
            self._cmd_vel_pub.publish(self._active_twist)

    def _uniform(self, low: float, high: float) -> float:
        return float(self._rng.uniform(low, high))

    def _header(self):
        ps = PoseStamped()
        ps.header.frame_id = self._command_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        return ps.header

    def _sample_next(self, current: str, types: list[str]) -> str:
        """Pick the next command, different from ``current`` when possible."""
        others = [t for t in types if t != current] or types
        return str(self._rng.choice(others))

    # ------------------------------------------------------------------ #
    # command activation
    # ------------------------------------------------------------------ #
    def _stop_all(self) -> None:
        """Stop streaming a twist and cancel any running kick."""
        self._active_twist = None
        self._velocity_profile = None
        self._cancel_kick()

    def _set_stand(self) -> None:
        self._cancel_kick()
        self._velocity_profile = None
        twist = Twist()
        twist.angular.x = 1.0  # non-x/y/yaw component -> stand request in the runner
        self._active_twist = twist

    # ------------------------------------------------------------------ #
    # ball placement
    # ------------------------------------------------------------------ #
    def _prepare_ball(self, command_type: str) -> None:
        """Position the ball for the given command (in front for a kick, else parked)."""
        if command_type == "kick":
            self._place_ball_for_kick()
        else:
            self._park_ball()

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
            self._move_ball_client.call_async(MoveBall.Request(offset=Vector3(x=-float(x), y=-float(y), z=0.0)))
        else:
            self.get_logger().warn("move_ball service unavailable.")

    def _park_ball(self) -> None:
        """Move the ball out of the way (used for every non-kick command)."""
        self._place_ball(*self._ball_park)

    def _place_ball_for_kick(self) -> None:
        """Random ball position directly in front of the robot's *current* pose.

        The robot is not reset between commands, so the placement is taken relative
        to where the robot is now (from tf), not the world origin. If the pose is
        unavailable the robot is assumed to be at the origin facing +x.
        """
        distance = self._uniform(*self._ball_distance_range)
        bearing = self._uniform(-self._ball_placement_cone, self._ball_placement_cone)
        rx, ry, ryaw = self._robot_pose_world()
        angle = ryaw + bearing
        self._place_ball(rx + distance * math.cos(angle), ry + distance * math.sin(angle))

    def _robot_pose_world(self) -> tuple[float, float, float]:
        """Robot (x, y, yaw) in the command frame from tf; origin/+x on failure."""
        try:
            tf = self._tf_buffer.lookup_transform(self._command_frame, self._robot_base_frame, Time())
        except Exception as e:
            self.get_logger().warn(
                f"Could not look up {self._robot_base_frame} in {self._command_frame} "
                f"({e}); placing the ball relative to the origin instead.",
                throttle_duration_sec=1.0,
            )
            return 0.0, 0.0, 0.0
        t = tf.transform.translation
        r = tf.transform.rotation
        yaw = math.atan2(2.0 * (r.w * r.z + r.x * r.y), 1.0 - 2.0 * (r.y * r.y + r.z * r.z))
        return t.x, t.y, yaw

    def activate(self, command_type: str) -> str:
        """Activate a command type with randomized parameters; return a description.

        Ball placement is handled by the run loop (ahead of the switch), not here.
        """
        self._stop_all()
        if command_type == "stand":
            self._set_stand()
            return "stand"
        if command_type == "velocity":
            return self._activate_velocity()
        if command_type == "goal_pose":
            return self._activate_goal_pose()
        if command_type == "path":
            return self._activate_path()
        if command_type == "kick":
            return self._activate_kick()
        self.get_logger().warn(f"Unknown command type '{command_type}', standing instead.")
        self._set_stand()
        return "stand (fallback)"

    # ------------------------------------------------------------------ #
    # velocity command (interpolated profile)
    # ------------------------------------------------------------------ #
    def _activate_velocity(self) -> str:
        times, waypoints, mode = self._build_velocity_profile(self._command_duration)
        self._active_twist = None
        self._velocity_profile = (self.get_clock().now(), times, waypoints)
        first = waypoints[0]
        return (
            f"velocity ({mode}, {len(waypoints)} pts) "
            f"start vx={first[0]:.2f} vy={first[1]:.2f} wz={first[2]:.2f}"
        )

    def _build_velocity_profile(self, duration: float):
        """Waypoint schedule for a velocity segment: (times, waypoints, mode).

        ``waypoints`` are (vx, vy, wz) targets ``velocity_hold_duration`` apart,
        each at most ``velocity_max_delta`` from the previous one. With probability
        ``velocity_straight_prob`` the segment is a single constant straight-line
        (forward-only) velocity instead.
        """
        if self._rng.random() < self._velocity_straight_prob:
            vx = self._uniform(*self._vel_x_range)
            return np.array([0.0]), np.array([[vx, 0.0, 0.0]], dtype=float), "straight"

        hold = max(self._velocity_hold, 1e-3)
        n = int(math.ceil(duration / hold)) + 1
        waypoints = np.empty((n, 3), dtype=float)
        waypoints[0] = [
            self._uniform(*self._vel_x_range),
            self._uniform(*self._vel_y_range),
            self._uniform(*self._vel_yaw_range),
        ]
        for i in range(1, n):
            waypoints[i] = self._clip_velocity(waypoints[i - 1] + self._random_velocity_delta())
        times = np.arange(n, dtype=float) * hold
        return times, waypoints, "interp"

    def _random_velocity_delta(self) -> np.ndarray:
        """A (dvx, dvy, dwz) step with norm at most ``velocity_max_delta``."""
        direction = self._rng.normal(size=3)
        norm = float(np.linalg.norm(direction))
        if norm > 0.0:
            direction /= norm
        return direction * self._rng.uniform(0.0, self._velocity_max_delta)

    def _clip_velocity(self, v: np.ndarray) -> np.ndarray:
        return np.array(
            [
                min(max(v[0], self._vel_x_range[0]), self._vel_x_range[1]),
                min(max(v[1], self._vel_y_range[0]), self._vel_y_range[1]),
                min(max(v[2], self._vel_yaw_range[0]), self._vel_yaw_range[1]),
            ]
        )

    def _velocity_twist_now(self) -> Twist:
        """Interpolate the active velocity profile at the current time."""
        start, times, waypoints = self._velocity_profile
        t = (self.get_clock().now() - start).nanoseconds / 1e9
        twist = Twist()
        twist.linear.x = float(np.interp(t, times, waypoints[:, 0]))
        twist.linear.y = float(np.interp(t, times, waypoints[:, 1]))
        twist.angular.z = float(np.interp(t, times, waypoints[:, 2]))
        return twist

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
        qw, qx, qy, qz = euler2quat(0, 0, yaw)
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
        goal.timeout = self._kick_duration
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
        # Reinitialize localization at the origin via a pose estimate. The heading
        # is offset (see the initial_yaw parameter) so the localization/map frame
        # matches the sim world the robot is reset and the ball is placed in.
        init = PoseWithCovarianceStamped()
        init.header.frame_id = "map"
        init.header.stamp = self.get_clock().now().to_msg()
        init.pose.pose.orientation.x = 0.0
        init.pose.pose.orientation.y = 0.0
        init.pose.pose.orientation.z = 1.0
        init.pose.pose.orientation.w = 0.0
        init.pose.covariance[0] = 0.25  # x
        init.pose.covariance[7] = 0.25  # y
        init.pose.covariance[35] = 0.06853891909122467  # yaw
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

        # A single reset to a known pose at the start; the robot is not reset again
        # between commands -- the commands simply switch.
        self.reset()
        self._sleep(self._settle_duration)

        # Stand briefly at the start while the ball is prepared for the first command.
        self._set_stand()
        self.get_logger().info("command: stand (intro)")
        current = str(self._rng.choice(types))
        self._prepare_ball(current)
        self._sleep(self._stand_duration)

        for i in range(self._num_commands):
            self.get_logger().info(f"command {i + 1}/{self._num_commands}: {self.activate(current)}")
            nxt = self._sample_next(current, types)
            # A kick runs for its own configurable duration.
            duration = self._kick_duration if current == "kick" else self._command_duration
            # Don't pre-place the ball earlier than the command lasts.
            lookahead = min(self._ball_lookahead, duration)
            # Run the command, then prepare the ball for the next one `lookahead`
            # seconds before switching (so a kick's ball is already in place).
            self._sleep(duration - lookahead)
            self._prepare_ball(nxt)
            self._sleep(lookahead)
            current = nxt

        # Stand once at the very end.
        self._set_stand()
        self.get_logger().info("command: stand (end)")
        self._sleep(self._stand_duration)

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
