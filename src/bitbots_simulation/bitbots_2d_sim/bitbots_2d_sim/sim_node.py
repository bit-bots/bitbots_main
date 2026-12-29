import threading
import time
from collections import deque

import rclpy
from bitbots_mujoco_sim.world import load_field_config
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PointStamped, Pose, PoseArray, PoseStamped, Twist, Vector3
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float32
from std_srvs.srv import Empty
from transforms3d.euler import euler2quat
from visualization_msgs.msg import MarkerArray

from bitbots_2d_sim.markers import build_dynamic_markers, build_field_markers
from bitbots_2d_sim.physics_2d import DEFAULT_TIMESTEP, Robot2D, World2D
from bitbots_msgs.srv import MoveBall

# ZED Mini camera intrinsics matching bitbots_mujoco_sim.camera (without importing mujoco).
CAMERA_WIDTH = 672
CAMERA_HEIGHT = 376
CAMERA_FX = 362.6533508300781
CAMERA_FY = 362.6533508300781

# Publish ground truth & camera_info every 3 steps at 50 Hz -> 16.67 Hz (aligned with MuJoCo).
GROUND_TRUTH_DIVIDER = 3


def _build_camera_info_template(frame_id: str) -> CameraInfo:
    cx = (CAMERA_WIDTH - 1) / 2.0
    cy = (CAMERA_HEIGHT - 1) / 2.0
    msg = CameraInfo()
    msg.header.frame_id = frame_id
    msg.width = CAMERA_WIDTH
    msg.height = CAMERA_HEIGHT
    msg.distortion_model = "plumb_bob"
    msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
    msg.k = [CAMERA_FX, 0.0, cx, 0.0, CAMERA_FY, cy, 0.0, 0.0, 1.0]
    msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    msg.p = [CAMERA_FX, 0.0, cx, 0.0, 0.0, CAMERA_FY, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return msg


def _robot_to_pose(robot: Robot2D) -> Pose:
    pose = Pose()
    pose.position.x = robot.x
    pose.position.y = robot.y
    pose.position.z = robot.z
    q = euler2quat(0.0, 0.0, robot.yaw, axes="sxyz")
    pose.orientation.w = float(q[0])
    pose.orientation.x = float(q[1])
    pose.orientation.y = float(q[2])
    pose.orientation.z = float(q[3])
    return pose


class Sim2DNode(Node):
    """Lightweight pure-Python 2D kinematic simulator ROS 2 node.

    Exposes the same /clock, ground_truth/*, camera_info, fake_motion/*, /reset_ball,
    and /move_ball interfaces as bitbots_mujoco_sim in kinematic mode, without MuJoCo
    or OpenGL dependencies.
    """

    def __init__(self) -> None:
        super().__init__("sim_2d")
        num_robots_spec = str(
            self.declare_parameter(
                "num_robots",
                "1",
                ParameterDescriptor(dynamic_typing=True),
            ).value
        )
        field_name = str(self.declare_parameter("fieldname", "hsl_kid").value)
        self.use_namespace = bool(self.declare_parameter("use_namespace", True).value)
        timestep = float(self.declare_parameter("timestep", DEFAULT_TIMESTEP).value)
        self.real_time_factor = float(self.declare_parameter("real_time_factor", 1.0).value)
        self.camera_optical_frame = str(
            self.declare_parameter("camera_optical_frame", "zed_left_camera_optical_frame").value
        )
        self.publish_markers = bool(self.declare_parameter("publish_markers", False).value)

        field_cfg = load_field_config(field_name)
        self.world = World2D(field_cfg, num_robots_spec, timestep=timestep)
        self._timestep_ns = round(self.world.timestep * 1e9)
        self._lock = threading.Lock()
        self._running = True

        self._time_msg = TimeMsg()
        self._clock_msg = Clock()

        # Global publishers
        self._clock_pub = self.create_publisher(Clock, "clock", 1)
        self._gt_ball_pub = self.create_publisher(PoseStamped, "ground_truth/ball", 1)
        self._gt_robots_pub = self.create_publisher(PoseArray, "ground_truth/robots", 1)
        self._markers_pub = None
        self._field_markers_pub = None
        self._ball_trail: deque[tuple[float, float]] = deque(maxlen=40)
        if self.publish_markers:
            field_qos = QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
            )
            self._field_markers_pub = self.create_publisher(MarkerArray, "sim_2d/field_markers", field_qos)
            self._markers_pub = self.create_publisher(MarkerArray, "sim_2d/markers", 1)
            self._field_markers_pub.publish(build_field_markers(field_cfg, self._time_msg))
            self.create_subscription(PointStamped, "/clicked_point", self._on_clicked_point, 1)

        # Per-robot publishers & subscriptions
        self._robot_gt_pubs = []
        self._robot_cam_info_pubs = []
        self._cam_info_template = _build_camera_info_template(self.camera_optical_frame)
        self._pending_kicks: list[tuple[float, float] | None] = [None] * len(self.world.robots)

        for robot in self.world.robots:
            prefix = f"{robot.namespace}/" if self.use_namespace else ""
            self._robot_gt_pubs.append(self.create_publisher(PoseStamped, f"{prefix}ground_truth/pose", 1))
            self._robot_cam_info_pubs.append(
                self.create_publisher(CameraInfo, f"{prefix}zed/zed_node/rgb/camera_info", 1)
            )
            idx = robot.index
            self.create_subscription(
                Twist,
                f"{prefix}fake_motion/cmd_vel",
                lambda msg, i=idx: self._on_cmd_vel(i, msg),
                1,
            )
            self.create_subscription(
                Vector3,
                f"{prefix}fake_motion/head_angles",
                lambda msg, i=idx: self._on_head_angles(i, msg),
                1,
            )
            self.create_subscription(
                Vector3,
                f"{prefix}fake_motion/kick_impulse",
                lambda msg, i=idx: self._on_kick_impulse(i, msg),
                1,
            )

        self.create_subscription(Float32, "real_time_factor", self._on_rtf, 1)
        self.create_service(Empty, "/reset_ball", self._on_reset_ball)
        self.create_service(MoveBall, "/move_ball", self._on_move_ball)

    def _on_cmd_vel(self, idx: int, msg: Twist) -> None:
        with self._lock:
            self.world.set_robot_cmd_vel(idx, msg.linear.x, msg.linear.y, msg.angular.z)

    def _on_head_angles(self, idx: int, msg: Vector3) -> None:
        with self._lock:
            self.world.set_robot_head(idx, msg.x, msg.y)

    def _on_kick_impulse(self, idx: int, msg: Vector3) -> None:
        with self._lock:
            self._pending_kicks[idx] = (float(msg.x), float(msg.y))

    def _on_rtf(self, msg: Float32) -> None:
        self.real_time_factor = float(msg.data)

    def _on_reset_ball(self, _req: Empty.Request, resp: Empty.Response) -> Empty.Response:
        with self._lock:
            self.world.reset_ball()
            self._ball_trail.clear()
        return resp

    def _on_move_ball(self, req: MoveBall.Request, resp: MoveBall.Response) -> MoveBall.Response:
        with self._lock:
            self.world.move_ball(req.offset.x, req.offset.y)
            self._ball_trail.clear()
        return resp

    def _on_clicked_point(self, msg: PointStamped) -> None:
        with self._lock:
            self.world.set_ball_position(msg.point.x, msg.point.y)
            self._ball_trail.clear()

    def step_once(self) -> None:
        with self._lock:
            for idx, pending in enumerate(self._pending_kicks):
                if pending is not None:
                    self.world.apply_kick(idx, pending[0], pending[1])
                    self._pending_kicks[idx] = None
            self.world.step()
            step_count = self.world.step_count
            robot_poses = [_robot_to_pose(robot) for robot in self.world.robots]
            ball_x, ball_y, ball_z = self.world.ball.x, self.world.ball.y, self.world.ball.z
            ball_vx, ball_vy = self.world.ball.vx, self.world.ball.vy
            publish_dyn = self._markers_pub is not None and (step_count % GROUND_TRUTH_DIVIDER == 0)
            if publish_dyn:
                if (
                    not self._ball_trail
                    or abs(self._ball_trail[-1][0] - ball_x) + abs(self._ball_trail[-1][1] - ball_y) > 0.01
                ):
                    self._ball_trail.append((ball_x, ball_y))
                robots_snapshot = [
                    Robot2D(
                        index=r.index,
                        x=r.x,
                        y=r.y,
                        yaw=r.yaw,
                        z=r.z,
                        head_yaw=r.head_yaw,
                        head_pitch=r.head_pitch,
                        team_color=r.team_color,
                        bot_id=r.bot_id,
                        is_goalie=r.is_goalie,
                    )
                    for r in self.world.robots
                ]
                trail_snapshot = list(self._ball_trail)
            else:
                robots_snapshot = []
                trail_snapshot = []

        step_ns = step_count * self._timestep_ns
        sec, nanosec = divmod(step_ns, 1_000_000_000)
        self._time_msg.sec = sec
        self._time_msg.nanosec = nanosec
        self._clock_msg.clock = self._time_msg
        self._clock_pub.publish(self._clock_msg)

        if step_count % GROUND_TRUTH_DIVIDER == 0:
            robots_msg = PoseArray()
            robots_msg.header.stamp = self._time_msg
            robots_msg.header.frame_id = "world"
            robots_msg.poses = robot_poses
            self._gt_robots_pub.publish(robots_msg)

            ball_msg = PoseStamped()
            ball_msg.header.stamp = self._time_msg
            ball_msg.header.frame_id = "world"
            ball_msg.pose.position.x = ball_x
            ball_msg.pose.position.y = ball_y
            ball_msg.pose.position.z = ball_z
            ball_msg.pose.orientation.w = 1.0
            self._gt_ball_pub.publish(ball_msg)

            self._cam_info_template.header.stamp = self._time_msg
            for idx, pose in enumerate(robot_poses):
                gt_msg = PoseStamped()
                gt_msg.header.stamp = self._time_msg
                gt_msg.header.frame_id = "world"
                gt_msg.pose = pose
                self._robot_gt_pubs[idx].publish(gt_msg)
                self._robot_cam_info_pubs[idx].publish(self._cam_info_template)

            if self._markers_pub is not None:
                markers = build_dynamic_markers(
                    robots_snapshot,
                    self.world.robot_radius,
                    (ball_x, ball_y, ball_z),
                    (ball_vx, ball_vy),
                    self.world.ball.radius,
                    trail_snapshot,
                    self._time_msg,
                )
                self._markers_pub.publish(markers)

    def run(self) -> None:
        next_wall = time.perf_counter()
        while self._running and rclpy.ok():
            self.step_once()
            rtf = self.real_time_factor
            if rtf > 0.0:
                next_wall += self.world.timestep / rtf
                now = time.perf_counter()
                sleep_s = next_wall - now
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                elif sleep_s < -0.5:
                    # Resync if significantly behind real time so we do not burst-catch-up.
                    next_wall = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Sim2DNode()
    executor = EventsExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.run()
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node._running = False
        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
