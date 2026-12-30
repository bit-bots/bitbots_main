from abc import ABC, abstractmethod
from typing import Optional

import numpy as np
import soccer_vision_3d_msgs.msg as sv3dm
import tf2_ros as tf2
from bitbots_global_planner import ObstacleMap, ObstacleMapConfig, PolygonObstacle, RoundObstacle
from bitbots_utils.utils import get_parameters_from_other_node
from geometry_msgs.msg import Point, Pose, PoseStamped, TransformStamped
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import Header
from tf2_geometry_msgs import PoseWithCovarianceStamped
from transforms3d.quaternions import quat2mat

from bitbots_path_planning import NodeWithConfig


def _apply_transform_xy(tf_msg: TransformStamped, points_xyz: np.ndarray) -> np.ndarray:
    """Apply a geometry_msgs TransformStamped to an (N, 3) array and return (N, 2) XY coordinates."""
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    rot = quat2mat([q.w, q.x, q.y, q.z])
    transformed = points_xyz @ rot[:2, :].T
    transformed[:, 0] += t.x
    transformed[:, 1] += t.y
    return transformed


class Planner(ABC):
    @abstractmethod
    def set_goal(self, pose: PoseStamped) -> None:
        pass

    @abstractmethod
    def cancel_goal(self) -> None:
        pass

    @abstractmethod
    def set_robots(self, robots: sv3dm.RobotArray) -> None:
        pass

    @abstractmethod
    def set_ball(self, ball: PoseWithCovarianceStamped) -> None:
        pass

    @abstractmethod
    def avoid_ball(self, state: bool) -> None:
        pass

    @abstractmethod
    def active(self) -> bool:
        pass

    @abstractmethod
    def step(self) -> Path:
        pass


class VisibilityPlanner(Planner):
    def __init__(self, node: NodeWithConfig, buffer: tf2.BufferInterface) -> None:
        self.node = node
        self.buffer = buffer
        self.robots: list[RoundObstacle] = []
        self.ball: Optional[RoundObstacle] = None
        self._latest_robots_msg: Optional[sv3dm.RobotArray] = None
        self._robots_dirty: bool = False
        self._latest_ball_msg: Optional[PoseWithCovarianceStamped] = None
        self._ball_dirty: bool = False
        self.goal: Optional[PoseStamped] = None
        self.base_footprint_frame: str = self.node.config.base_footprint_frame
        self.ball_obstacle_active: bool = True
        self.frame: str = self.node.config.map.planning_frame

        # Get the field dimensions from the global parameter blackboard
        field_parameters = get_parameters_from_other_node(
            self.node, "/parameter_blackboard", ["field.size.x", "field.goal.width", "field.goal.depth"]
        )
        # Create static obstacles for both goals, so we don't plan paths through them
        self.goal_obstacles: list[PolygonObstacle] = self._create_goal_obstacles(
            field_length=field_parameters["field.size.x"],
            goal_width=field_parameters["field.goal.width"],
            goal_depth=field_parameters["field.goal.depth"],
        )

    def _create_goal_obstacles(
        self, field_length: float, goal_width: float, goal_depth: float
    ) -> list[PolygonObstacle]:
        """
        Creates a U-shaped obstacle for each goal covering its sides and back.
        The back wall is extended away from the field, so we don't plan paths through
        the narrow space behind the goal.
        """
        wall_width = self.node.config.map.goal_obstacle.width
        back_extension = self.node.config.map.goal_obstacle.back_extension

        x_goal_line = field_length / 2
        x_back_inner = x_goal_line + goal_depth
        x_back_outer = x_back_inner + wall_width + back_extension
        y_inner = goal_width / 2
        y_outer = y_inner + wall_width

        # U-shaped polygon opening towards the field (here for the goal in positive x direction)
        vertices = [
            (x_goal_line, -y_outer),
            (x_back_outer, -y_outer),
            (x_back_outer, y_outer),
            (x_goal_line, y_outer),
            (x_goal_line, y_inner),
            (x_back_inner, y_inner),
            (x_back_inner, -y_inner),
            (x_goal_line, -y_inner),
        ]
        # Place one goal obstacle on each side of the field (mirrored in x)
        return [PolygonObstacle([(side * x, y) for x, y in vertices]) for side in (-1, 1)]

    def set_robots(self, robots: sv3dm.RobotArray):
        self._latest_robots_msg = robots
        self._robots_dirty = True

    def set_ball(self, ball: PoseWithCovarianceStamped) -> None:
        self._latest_ball_msg = ball
        self._ball_dirty = True

    def _refresh_obstacles(self, base_tf: TransformStamped) -> None:
        """Lazily transform the latest robot and ball messages into the planning frame once per step."""
        tf_cache: dict[str, TransformStamped] = {self.base_footprint_frame: base_tf}

        if self._robots_dirty:
            self._robots_dirty = False
            robots_msg = self._latest_robots_msg
            if robots_msg is None or not robots_msg.robots:
                self.robots = []
            else:
                src_frame = robots_msg.header.frame_id
                n = len(robots_msg.robots)
                radii = [max(float(r.bb.size.x), float(r.bb.size.y)) / 2.0 for r in robots_msg.robots]
                if src_frame == self.frame:
                    self.robots = [
                        RoundObstacle(
                            center=(float(r.bb.center.position.x), float(r.bb.center.position.y)),
                            radius=rad,
                        )
                        for r, rad in zip(robots_msg.robots, radii, strict=True)
                    ]
                else:
                    tf_msg = tf_cache.get(src_frame)
                    if tf_msg is None:
                        try:
                            tf_msg = self.buffer.lookup_transform(self.frame, src_frame, Time())
                            tf_cache[src_frame] = tf_msg
                        except (tf2.ConnectivityException, tf2.LookupException, tf2.ExtrapolationException) as e:
                            self.node.get_logger().warn(str(e))
                            self.robots = []
                            tf_msg = None
                    if tf_msg is not None:
                        pts = np.empty((n, 3), dtype=float)
                        for i, r in enumerate(robots_msg.robots):
                            pos = r.bb.center.position
                            pts[i, 0] = pos.x
                            pts[i, 1] = pos.y
                            pts[i, 2] = pos.z
                        xy = _apply_transform_xy(tf_msg, pts)
                        self.robots = [
                            RoundObstacle(center=(float(xy[i, 0]), float(xy[i, 1])), radius=radii[i]) for i in range(n)
                        ]

        if self._ball_dirty:
            self._ball_dirty = False
            ball_msg = self._latest_ball_msg
            if ball_msg is None:
                self.ball = None
            else:
                src_frame = ball_msg.header.frame_id
                pos = ball_msg.pose.pose.position
                ball_radius = self.node.config.map.ball_diameter / 2.0
                if src_frame == self.frame:
                    self.ball = RoundObstacle(center=(float(pos.x), float(pos.y)), radius=ball_radius)
                else:
                    tf_msg = tf_cache.get(src_frame)
                    if tf_msg is None:
                        try:
                            tf_msg = self.buffer.lookup_transform(self.frame, src_frame, Time())
                            tf_cache[src_frame] = tf_msg
                        except (tf2.ConnectivityException, tf2.LookupException, tf2.ExtrapolationException) as e:
                            self.ball = None
                            self.node.get_logger().warn(str(e))
                            tf_msg = None
                    if tf_msg is not None:
                        xy = _apply_transform_xy(tf_msg, np.array([[pos.x, pos.y, pos.z]], dtype=float))
                        self.ball = RoundObstacle(center=(float(xy[0, 0]), float(xy[0, 1])), radius=ball_radius)

    def set_goal(self, pose: PoseStamped) -> None:
        """
        Updates the goal pose
        """
        pose.header.stamp = Time(clock_type=self.node.get_clock().clock_type).to_msg()
        self.goal = pose

    def avoid_ball(self, state: bool) -> None:
        """
        Activates or deactivates the ball obstacle
        """
        self.ball_obstacle_active = state

    def cancel_goal(self) -> None:
        """
        Removes the current goal
        """
        self.goal = None
        self.path = None

    def active(self) -> bool:
        """
        Determine if we have an active goal
        """
        return self.goal is not None

    def step_with_pose(self) -> tuple[Path, Pose]:
        """
        Computes the next path to the goal and also returns the robot's current pose in the planning frame.
        """
        assert self.goal is not None, "No goal set"
        # Define goal
        goal = (self.goal.pose.position.x, self.goal.pose.position.y)
        # Get our current transform once and share it with obstacle transforms + controller
        base_tf = self.buffer.lookup_transform(self.frame, self.base_footprint_frame, Time(), Duration(seconds=0.2))
        t = base_tf.transform.translation
        start = (t.x, t.y)
        current_pose = Pose(
            position=Point(x=t.x, y=t.y, z=t.z),
            orientation=base_tf.transform.rotation,
        )

        # Lazily transform latest robot and ball messages into the planning frame
        self._refresh_obstacles(base_tf)

        # Configure how obstacles are represented
        config = ObstacleMapConfig(
            robot_radius=self.node.config.map.inflation.robot_radius,
            margin=self.node.config.map.inflation.obstacle_margin,
            num_vertices=12,
        )
        # Add robots to obstacles
        obstacles: list[RoundObstacle | PolygonObstacle] = list(self.robots)
        # Add ball to obstacles if active
        if self.ball is not None:
            obstacles.append(self.ball)
        # Add the static goal obstacles
        obstacles.extend(self.goal_obstacles)
        obstacle_map = ObstacleMap(config, obstacles)

        # Calculate the shortest path
        path = obstacle_map.shortest_path(start, goal)

        # Convert the path to ROS messages
        poses: list[PoseStamped] = []
        for x, y in path:
            pose = PoseStamped()
            pose.pose.position.x = x
            pose.pose.position.y = y
            poses.append(pose)
        poses.append(self.goal)

        # Generate the path message
        path_msg = Path(
            header=Header(frame_id=self.frame, stamp=self.node.get_clock().now().to_msg()),
            poses=poses,
        )
        return path_msg, current_pose

    def step(self) -> Path:
        """
        Computes the next path to the goal
        """
        path_msg, _ = self.step_with_pose()
        return path_msg
