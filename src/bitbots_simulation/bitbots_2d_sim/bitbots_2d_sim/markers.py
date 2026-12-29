"""Rich RViz2 MarkerArray builders for bitbots_2d_sim."""

from __future__ import annotations

import math
from collections.abc import Sequence

from bitbots_mujoco_sim.autoref import GameStateSnapshot
from bitbots_mujoco_sim.autoref_gui import format_hud_text
from bitbots_mujoco_sim.game_setup import team_index_to_side
from bitbots_mujoco_sim.world import GOAL_POST_RADIUS, FieldConfig, get_robot_jersey_color
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, Pose, Vector3
from soccer_field_map_generator.generator import load_config_file
from soccer_field_map_generator.mesh import generate_line_mesh
from std_msgs.msg import ColorRGBA
from transforms3d.euler import euler2quat
from visualization_msgs.msg import Marker, MarkerArray

from bitbots_2d_sim.physics_2d import Robot2D

FIELD_TURF_COLOR = ColorRGBA(r=0.14, g=0.48, b=0.19, a=1.0)
FIELD_LINE_COLOR = ColorRGBA(r=0.96, g=0.96, b=0.96, a=1.0)
GOAL_POST_COLOR = ColorRGBA(r=0.95, g=0.95, b=0.95, a=1.0)
GOAL_NET_COLOR = ColorRGBA(r=0.90, g=0.92, b=0.95, a=0.25)
HEADING_ARROW_COLOR = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
BALL_COLOR = ColorRGBA(r=1.0, g=0.48, b=0.05, a=1.0)
BALL_VEL_COLOR = ColorRGBA(r=1.0, g=0.88, b=0.15, a=0.95)
LABEL_COLOR = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)

CAMERA_HALF_FOV_RAD = math.atan(336.0 / 362.6533508300781)
CAMERA_HEIGHT_M = 0.58
FOV_MIN_RANGE_M = 0.9
FOV_MAX_RANGE_M = 4.2
FOV_ARC_SEGMENTS = 10
ROBOT_VISUAL_HEIGHT_M = 0.55
BALL_VEL_MIN_SPEED_MPS = 0.15


def _pt(x: float, y: float, z: float) -> Point:
    return Point(x=float(x), y=float(y), z=float(z))


def _yaw_pose(x: float, y: float, z: float, yaw: float) -> Pose:
    pose = Pose()
    pose.position.x = float(x)
    pose.position.y = float(y)
    pose.position.z = float(z)
    q = euler2quat(0.0, 0.0, yaw, axes="sxyz")
    pose.orientation.w = float(q[0])
    pose.orientation.x = float(q[1])
    pose.orientation.y = float(q[2])
    pose.orientation.z = float(q[3])
    return pose


def _build_field_lines_marker(field_config: FieldConfig, stamp: TimeMsg, frame_id: str) -> Marker:
    """Build exact white field-line geometry via soccer_field_map_generator when available."""
    marker = Marker()
    marker.header.stamp = stamp
    marker.header.frame_id = frame_id
    marker.ns = "field_lines"
    marker.id = 0
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.color = FIELD_LINE_COLOR

    if field_config.map_generator_config_path is not None and field_config.map_generator_config_path.is_file():
        with open(field_config.map_generator_config_path, encoding="utf-8") as config_file:
            params = load_config_file(config_file)
        if params is None:
            raise ValueError(
                f"Invalid soccer_field_map_generator config file '{field_config.map_generator_config_path}'."
            )
        vertices, faces = generate_line_mesh(params, z_offset=0.002)
        marker.type = Marker.TRIANGLE_LIST
        marker.scale = Vector3(x=1.0, y=1.0, z=1.0)
        pts = [_pt(v[0], v[1], v[2]) for v in vertices]
        marker.points = [pts[idx] for face in faces for idx in face]
        return marker

    # Fallback outline + halfway line when no map_generator.yaml is present.
    hx = field_config.length / 2.0
    hy = field_config.width / 2.0
    z = 0.002
    marker.type = Marker.LINE_LIST
    marker.scale = Vector3(x=0.05, y=0.0, z=0.0)
    marker.points = [
        _pt(-hx, -hy, z),
        _pt(hx, -hy, z),
        _pt(hx, -hy, z),
        _pt(hx, hy, z),
        _pt(hx, hy, z),
        _pt(-hx, hy, z),
        _pt(-hx, hy, z),
        _pt(-hx, -hy, z),
        _pt(0.0, -hy, z),
        _pt(0.0, hy, z),
    ]
    return marker


def build_field_markers(field_config: FieldConfig, stamp: TimeMsg, frame_id: str = "world") -> MarkerArray:
    """Build latched static markers for the pitch turf, field lines, and both goals."""
    markers: list[Marker] = []

    # 1. Green turf plane covering pitch + padding.
    turf = Marker()
    turf.header.stamp = stamp
    turf.header.frame_id = frame_id
    turf.ns = "field_turf"
    turf.id = 0
    turf.type = Marker.CUBE
    turf.action = Marker.ADD
    turf.pose.position.z = -0.005
    turf.pose.orientation.w = 1.0
    turf.scale = Vector3(
        x=field_config.length + 2.0 * field_config.padding,
        y=field_config.width + 2.0 * field_config.padding,
        z=0.01,
    )
    turf.color = FIELD_TURF_COLOR
    markers.append(turf)

    # 2. Exact white field lines.
    markers.append(_build_field_lines_marker(field_config, stamp, frame_id))

    # 3. Goal posts, crossbars, and translucent nets at both ends.
    hx = field_config.length / 2.0
    ghw = field_config.goal_width / 2.0
    gd = field_config.goal_depth
    gh = field_config.goal_height
    post_d = 2.0 * GOAL_POST_RADIUS

    goal_id = 0
    for sign in (-1.0, 1.0):
        x_front = sign * hx
        x_back = sign * (hx + gd)
        x_mid = 0.5 * (x_front + x_back)

        # Left & right vertical goal posts
        for py in (-ghw, ghw):
            post = Marker()
            post.header.stamp = stamp
            post.header.frame_id = frame_id
            post.ns = "goals"
            post.id = goal_id
            goal_id += 1
            post.type = Marker.CYLINDER
            post.action = Marker.ADD
            post.pose.position.x = x_front
            post.pose.position.y = py
            post.pose.position.z = gh / 2.0
            post.pose.orientation.w = 1.0
            post.scale = Vector3(x=post_d, y=post_d, z=gh)
            post.color = GOAL_POST_COLOR
            markers.append(post)

        # Crossbar
        bar = Marker()
        bar.header.stamp = stamp
        bar.header.frame_id = frame_id
        bar.ns = "goals"
        bar.id = goal_id
        goal_id += 1
        bar.type = Marker.CUBE
        bar.action = Marker.ADD
        bar.pose.position.x = x_front
        bar.pose.position.y = 0.0
        bar.pose.position.z = gh
        bar.pose.orientation.w = 1.0
        bar.scale = Vector3(x=post_d, y=field_config.goal_width + post_d, z=post_d)
        bar.color = GOAL_POST_COLOR
        markers.append(bar)

        # Translucent net box (back & side enclosure)
        net = Marker()
        net.header.stamp = stamp
        net.header.frame_id = frame_id
        net.ns = "goal_nets"
        net.id = goal_id
        goal_id += 1
        net.type = Marker.CUBE
        net.action = Marker.ADD
        net.pose.position.x = x_mid
        net.pose.position.y = 0.0
        net.pose.position.z = gh / 2.0
        net.pose.orientation.w = 1.0
        net.scale = Vector3(x=gd, y=field_config.goal_width, z=gh)
        net.color = GOAL_NET_COLOR
        markers.append(net)

    return MarkerArray(markers=markers)


def _fov_ground_range(head_pitch: float) -> float:
    if head_pitch <= 0.08:
        return FOV_MAX_RANGE_M
    return max(FOV_MIN_RANGE_M, min(FOV_MAX_RANGE_M, CAMERA_HEIGHT_M / math.tan(head_pitch)))


def build_dynamic_markers(
    robots: Sequence[Robot2D],
    robot_radius: float,
    ball_pos: tuple[float, float, float],
    ball_vel: tuple[float, float],
    ball_radius: float,
    ball_trail: Sequence[tuple[float, float]],
    stamp: TimeMsg,
    frame_id: str = "world",
    *,
    autoref_snapshot: GameStateSnapshot | None = None,
    hud_y: float = 4.1,
) -> MarkerArray:
    """Build per-frame dynamic markers for robots, headings, FOV wedges, labels, ball, and trail."""
    markers: list[Marker] = []
    bx, by, bz = ball_pos
    bvx, bvy = ball_vel

    # 1. Ball sphere
    ball_m = Marker()
    ball_m.header.stamp = stamp
    ball_m.header.frame_id = frame_id
    ball_m.ns = "ball"
    ball_m.id = 0
    ball_m.type = Marker.SPHERE
    ball_m.action = Marker.ADD
    ball_m.pose.position.x = float(bx)
    ball_m.pose.position.y = float(by)
    ball_m.pose.position.z = float(bz)
    ball_m.pose.orientation.w = 1.0
    d = 2.0 * ball_radius
    ball_m.scale = Vector3(x=d, y=d, z=d)
    ball_m.color = BALL_COLOR
    markers.append(ball_m)

    # 2. Ball velocity arrow (hidden cleanly via DELETE when stationary)
    vel_m = Marker()
    vel_m.header.stamp = stamp
    vel_m.header.frame_id = frame_id
    vel_m.ns = "ball_velocity"
    vel_m.id = 0
    vel_m.type = Marker.ARROW
    speed = math.hypot(bvx, bvy)
    if speed >= BALL_VEL_MIN_SPEED_MPS:
        vel_m.action = Marker.ADD
        arrow_len = min(2.0, 0.35 * speed)
        vel_m.points = [
            _pt(bx, by, bz),
            _pt(bx + bvx / speed * arrow_len, by + bvy / speed * arrow_len, bz),
        ]
        vel_m.scale = Vector3(x=0.035, y=0.08, z=0.10)
        vel_m.color = BALL_VEL_COLOR
    else:
        vel_m.action = Marker.DELETE
    markers.append(vel_m)

    # 3. Fading ball trail
    trail_m = Marker()
    trail_m.header.stamp = stamp
    trail_m.header.frame_id = frame_id
    trail_m.ns = "ball_trail"
    trail_m.id = 0
    trail_m.type = Marker.LINE_STRIP
    if len(ball_trail) >= 2:
        trail_m.action = Marker.ADD
        trail_m.pose.orientation.w = 1.0
        trail_m.scale = Vector3(x=0.04, y=0.0, z=0.0)
        n_pts = len(ball_trail)
        trail_m.points = [_pt(px, py, 0.02) for px, py in ball_trail]
        trail_m.colors = [
            ColorRGBA(r=1.0, g=0.6, b=0.15, a=0.12 + 0.78 * (i / max(1, n_pts - 1))) for i in range(n_pts)
        ]
    else:
        trail_m.action = Marker.DELETE
    markers.append(trail_m)

    # 4. Robots: body cylinder, heading arrow, camera FOV wedge, and floating ID label
    penalized_keys = {(p.side, p.player) for p in autoref_snapshot.penalties} if autoref_snapshot is not None else set()
    for robot in robots:
        r_u8, g_u8, b_u8 = get_robot_jersey_color(robot.team_color, is_goalie=robot.is_goalie)
        r_f, g_f, b_f = r_u8 / 255.0, g_u8 / 255.0, b_u8 / 255.0
        is_penalized = (team_index_to_side(robot.team_color), robot.bot_id) in penalized_keys

        # Body cylinder
        body = Marker()
        body.header.stamp = stamp
        body.header.frame_id = frame_id
        body.ns = "robots"
        body.id = robot.index
        body.type = Marker.CYLINDER
        body.action = Marker.ADD
        body.pose = _yaw_pose(robot.x, robot.y, ROBOT_VISUAL_HEIGHT_M / 2.0, robot.yaw)
        body.scale = Vector3(x=2.0 * robot_radius, y=2.0 * robot_radius, z=ROBOT_VISUAL_HEIGHT_M)
        body.color = ColorRGBA(r=r_f, g=g_f, b=b_f, a=0.45 if is_penalized else 1.0)
        markers.append(body)

        # Heading arrow on top of robot
        arrow = Marker()
        arrow.header.stamp = stamp
        arrow.header.frame_id = frame_id
        arrow.ns = "robot_headings"
        arrow.id = robot.index
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose = _yaw_pose(robot.x, robot.y, ROBOT_VISUAL_HEIGHT_M + 0.03, robot.yaw)
        arrow.scale = Vector3(x=robot_radius * 2.1, y=0.055, z=0.055)
        arrow.color = HEADING_ARROW_COLOR
        markers.append(arrow)

        # Head-camera FOV ground wedge
        fov = Marker()
        fov.header.stamp = stamp
        fov.header.frame_id = frame_id
        fov.ns = "robot_fov"
        fov.id = robot.index
        fov.type = Marker.TRIANGLE_LIST
        fov.action = Marker.ADD
        fov.pose.orientation.w = 1.0
        fov.scale = Vector3(x=1.0, y=1.0, z=1.0)
        fov.color = ColorRGBA(r=r_f, g=g_f, b=b_f, a=0.16)
        fov_range = _fov_ground_range(robot.head_pitch)
        center_yaw = robot.yaw + robot.head_yaw
        origin_pt = _pt(robot.x, robot.y, 0.015)
        arc_pts = [
            _pt(
                robot.x
                + fov_range
                * math.cos(center_yaw - CAMERA_HALF_FOV_RAD + 2.0 * CAMERA_HALF_FOV_RAD * i / FOV_ARC_SEGMENTS),
                robot.y
                + fov_range
                * math.sin(center_yaw - CAMERA_HALF_FOV_RAD + 2.0 * CAMERA_HALF_FOV_RAD * i / FOV_ARC_SEGMENTS),
                0.015,
            )
            for i in range(FOV_ARC_SEGMENTS + 1)
        ]
        fov_tris: list[Point] = []
        for p0, p1 in zip(arc_pts[:-1], arc_pts[1:], strict=True):
            fov_tris.extend((origin_pt, p0, p1))
        fov.points = fov_tris
        markers.append(fov)

        # Floating team/ID/role label
        team_tag = "B" if robot.team_color == 0 else "R"
        role_suffix = " (G)" if robot.is_goalie else ""
        pen_suffix = " [PEN]" if is_penalized else ""
        label = Marker()
        label.header.stamp = stamp
        label.header.frame_id = frame_id
        label.ns = "robot_labels"
        label.id = robot.index
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = float(robot.x)
        label.pose.position.y = float(robot.y)
        label.pose.position.z = ROBOT_VISUAL_HEIGHT_M + 0.30
        label.pose.orientation.w = 1.0
        label.scale = Vector3(x=0.0, y=0.0, z=0.22)
        label.color = LABEL_COLOR
        label.text = f"{team_tag}{robot.bot_id}{role_suffix}{pen_suffix}"
        markers.append(label)

    # 5. Optional floating autoref scoreboard & game-state HUD above the top sideline
    if autoref_snapshot is not None:
        hud = Marker()
        hud.header.stamp = stamp
        hud.header.frame_id = frame_id
        hud.ns = "autoref_hud"
        hud.id = 0
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = 0.0
        hud.pose.position.y = float(hud_y)
        hud.pose.position.z = 0.8
        hud.pose.orientation.w = 1.0
        hud.scale = Vector3(x=0.0, y=0.0, z=0.35)
        hud.color = LABEL_COLOR
        hud.text = format_hud_text(autoref_snapshot)
        markers.append(hud)

    return MarkerArray(markers=markers)
