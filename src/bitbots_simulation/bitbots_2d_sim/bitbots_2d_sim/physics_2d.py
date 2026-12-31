import math
from dataclasses import dataclass

import numpy as np
from bitbots_mujoco_sim.world import (
    GOAL_POST_RADIUS,
    FieldConfig,
    compute_game_settings,
    compute_robot_poses,
    parse_num_robots,
)

# Default physical parameters matching the MuJoCo kinematic simulator.
DEFAULT_TIMESTEP = 0.02
DEFAULT_ROBOT_RADIUS = 0.18
DEFAULT_ROBOT_BASE_HEIGHT = 0.385
DEFAULT_BALL_RADIUS = 0.07
DEFAULT_BALL_FRICTION_DECEL = 1.020
DEFAULT_BALL_LINEAR_DRAG = 0.174
DEFAULT_KICK_REACH = 0.55
DEFAULT_WALL_RESTITUTION = 0.35
DEFAULT_NET_RESTITUTION = 0.2
DEFAULT_POST_RESTITUTION = 0.6
DEFAULT_ROBOT_BALL_RESTITUTION = 0.45
VALID_CONTACT_MODELS = ("cylinder", "dribble_impulse", "dual_foot", "hybrid")
DEFAULT_CONTACT_MODEL = "cylinder"

# Dual-foot kinematic parameters matching pi_plus.xml hip spacing and AMP walk cadence.
DUAL_FOOT_Y_OFFSET = 0.085
DUAL_FOOT_X_BIAS = 0.02
DUAL_FOOT_RADIUS = 0.065
DUAL_FOOT_CADENCE_HZ = 2.0
DUAL_FOOT_RESTITUTION = 0.35
HYBRID_FOOT_RESTITUTION = 0.45
DRIBBLE_IMPULSE_COOLDOWN_S = 0.32
DRIBBLE_IMPULSE_BALL_RADIUS = 0.11


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class Robot2D:
    """Planar kinematic state for one robot in the 2D soccer world."""

    index: int
    x: float
    y: float
    yaw: float
    z: float = DEFAULT_ROBOT_BASE_HEIGHT
    cmd_vx: float = 0.0
    cmd_vy: float = 0.0
    cmd_wz: float = 0.0
    head_yaw: float = 0.0
    head_pitch: float = 0.25
    team_color: int = 0
    bot_id: int = 1
    is_goalie: bool = False
    gait_phase: float = 0.0
    dribble_cooldown: float = 0.0

    @property
    def domain(self) -> int:
        return 11 + self.index

    @property
    def namespace(self) -> str:
        return f"robot{self.domain}"


@dataclass
class Ball2D:
    """Planar state of the soccer ball."""

    x: float = 0.0
    y: float = 0.0
    z: float = DEFAULT_BALL_RADIUS
    vx: float = 0.0
    vy: float = 0.0
    radius: float = DEFAULT_BALL_RADIUS


class World2D:
    """Pure-Python 2D planar soccer physics engine (no MuJoCo or OpenGL required)."""

    def __init__(
        self,
        field_config: FieldConfig,
        num_robots: tuple[int, int] | str | int,
        *,
        timestep: float = DEFAULT_TIMESTEP,
        robot_radius: float = DEFAULT_ROBOT_RADIUS,
        ball_friction_decel: float = DEFAULT_BALL_FRICTION_DECEL,
        ball_linear_drag: float = DEFAULT_BALL_LINEAR_DRAG,
        kick_reach: float = DEFAULT_KICK_REACH,
        contact_model: str = DEFAULT_CONTACT_MODEL,
        rng: np.random.Generator | None = None,
    ) -> None:
        if timestep <= 0.0:
            raise ValueError(f"timestep must be strictly positive, got {timestep}")
        if ball_friction_decel < 0.0 or ball_linear_drag < 0.0:
            raise ValueError("ball friction and linear drag coefficients must be non-negative")
        if contact_model not in VALID_CONTACT_MODELS:
            raise ValueError(f"contact_model must be one of {VALID_CONTACT_MODELS}, got {contact_model!r}")
        self.field_config = field_config
        self.teams = parse_num_robots(num_robots)
        self.timestep = float(timestep)
        self.robot_radius = float(robot_radius)
        self.ball_friction_decel = float(ball_friction_decel)
        self.ball_linear_drag = float(ball_linear_drag)
        self.kick_reach = float(kick_reach)
        self.contact_model = contact_model
        self._rng = rng if rng is not None else np.random.default_rng(42)

        self.outer_half_x = field_config.length / 2.0 + field_config.padding
        self.outer_half_y = field_config.width / 2.0 + field_config.padding
        self.goal_half_w = field_config.goal_width / 2.0
        self.goal_depth = field_config.goal_depth
        self.field_half_x = field_config.length / 2.0

        # Four front goal post centers (x, y) for elastic post collisions.
        self._goal_posts: tuple[tuple[float, float], ...] = (
            (self.field_half_x, -self.goal_half_w),
            (self.field_half_x, self.goal_half_w),
            (-self.field_half_x, -self.goal_half_w),
            (-self.field_half_x, self.goal_half_w),
        )

        poses = compute_robot_poses(self.teams, field_config.length, field_config.width)
        settings = compute_game_settings(self.teams)
        self.robots: list[Robot2D] = [
            Robot2D(
                index=idx,
                x=float(x),
                y=float(y),
                yaw=float(yaw),
                team_color=int(setting["team_color"]),
                bot_id=int(setting["bot_id"]),
                is_goalie=(setting["role"] == "goalie"),
                gait_phase=(idx * 1.73) % math.tau,
            )
            for idx, ((x, y, yaw), setting) in enumerate(zip(poses, settings, strict=True))
        ]
        self.ball = Ball2D()
        self.step_count = 0
        self.time = 0.0
        self._pending_kick_contacts: list[int] = []
        self.last_step_ball_contacts: list[int] = []

    def set_robot_cmd_vel(self, robot_index: int, vx: float, vy: float, wz: float) -> None:
        robot = self.robots[robot_index]
        robot.cmd_vx = float(vx)
        robot.cmd_vy = float(vy)
        robot.cmd_wz = float(wz)

    def set_robot_head(self, robot_index: int, yaw: float, pitch: float) -> None:
        robot = self.robots[robot_index]
        robot.head_yaw = float(yaw)
        robot.head_pitch = float(pitch)

    def apply_kick(self, robot_index: int, body_vx: float, body_vy: float) -> bool:
        """Apply a robot body-frame kick impulse to the ball if it is within kick reach."""
        robot = self.robots[robot_index]
        if math.hypot(self.ball.x - robot.x, self.ball.y - robot.y) > self.kick_reach:
            return False
        cos_y = math.cos(robot.yaw)
        sin_y = math.sin(robot.yaw)
        self.ball.vx = cos_y * float(body_vx) - sin_y * float(body_vy)
        self.ball.vy = sin_y * float(body_vx) + cos_y * float(body_vy)
        if robot_index not in self._pending_kick_contacts:
            self._pending_kick_contacts.append(robot_index)
        return True

    def place_robot(self, robot_index: int, x: float, y: float, yaw: float) -> None:
        """Teleport a robot to an upright planar pose and zero its velocity commands."""
        robot = self.robots[robot_index]
        robot.x = float(x)
        robot.y = float(y)
        robot.yaw = _wrap_angle(float(yaw))
        robot.cmd_vx = 0.0
        robot.cmd_vy = 0.0
        robot.cmd_wz = 0.0

    def place_ball(self, x: float, y: float, z: float | None = None) -> None:
        """Place the ball directly at (x, y[, z]) and zero its velocity (used by autoref)."""
        self.ball.x = float(x)
        self.ball.y = float(y)
        self.ball.z = self.ball.radius if z is None else float(z)
        self.ball.vx = 0.0
        self.ball.vy = 0.0

    def reset_ball(self) -> None:
        self.ball.x = 0.0
        self.ball.y = 0.0
        self.ball.vx = 0.0
        self.ball.vy = 0.0

    def move_ball(self, dx: float, dy: float) -> None:
        self.ball.x += float(dx)
        self.ball.y += float(dy)
        self.ball.vx = 0.0
        self.ball.vy = 0.0

    def set_ball_position(self, x: float, y: float) -> None:
        max_bx = self.outer_half_x - self.ball.radius
        max_by = self.outer_half_y - self.ball.radius
        self.ball.x = float(np.clip(x, -max_bx, max_bx))
        self.ball.y = float(np.clip(y, -max_by, max_by))
        self.ball.vx = 0.0
        self.ball.vy = 0.0

    def step(self) -> None:
        """Advance robot kinematics, collisions, and 2D ball dynamics by one timestep."""
        dt = self.timestep
        self.step_count += 1
        self.time = self.step_count * dt

        # 1. Integrate robot planar poses and clamp to outer pitch bounds.
        max_rx = self.outer_half_x - self.robot_radius
        max_ry = self.outer_half_y - self.robot_radius
        robot_world_vels: list[tuple[float, float]] = []
        for robot in self.robots:
            cos_y = math.cos(robot.yaw)
            sin_y = math.sin(robot.yaw)
            vx_w = cos_y * robot.cmd_vx - sin_y * robot.cmd_vy
            vy_w = sin_y * robot.cmd_vx + cos_y * robot.cmd_vy
            robot.x = float(np.clip(robot.x + vx_w * dt, -max_rx, max_rx))
            robot.y = float(np.clip(robot.y + vy_w * dt, -max_ry, max_ry))
            robot.yaw = _wrap_angle(robot.yaw + robot.cmd_wz * dt)
            robot_world_vels.append((vx_w, vy_w))

        # 2. Resolve robot-goalpost collisions.
        post_min_dist = self.robot_radius + GOAL_POST_RADIUS
        for robot in self.robots:
            for px, py in self._goal_posts:
                dx = robot.x - px
                dy = robot.y - py
                dist = math.hypot(dx, dy)
                if dist < post_min_dist:
                    nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
                    robot.x = px + nx * post_min_dist
                    robot.y = py + ny * post_min_dist

        # 3. Separate overlapping robots.
        if self.contact_model == "cylinder":
            eff_robot_radius = self.robot_radius
        elif self.contact_model == "dual_foot":
            eff_robot_radius = min(self.robot_radius, 0.15)
        else:
            eff_robot_radius = min(self.robot_radius, 0.14)
        min_robot_dist = 2.0 * eff_robot_radius
        n_robots = len(self.robots)
        for i in range(n_robots):
            for j in range(i + 1, n_robots):
                ri, rj = self.robots[i], self.robots[j]
                dx = rj.x - ri.x
                dy = rj.y - ri.y
                dist = math.hypot(dx, dy)
                if dist < min_robot_dist:
                    nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
                    push = 0.5 * (min_robot_dist - dist)
                    ri.x -= nx * push
                    ri.y -= ny * push
                    rj.x += nx * push
                    rj.y += ny * push
                    if self.contact_model in ("dribble_impulse", "hybrid"):
                        # Glancing tangential slip when two robots push head-on so symmetric
                        # disc/torso contact pivots instead of deadlocking dead-center.
                        tx, ty = -ny, nx
                        vix, viy = robot_world_vels[i]
                        vjx, vjy = robot_world_vels[j]
                        rel_vt = (vjx - vix) * tx + (vjy - viy) * ty
                        if abs(rel_vt) > 1e-3:
                            slip_sign = 1.0 if rel_vt > 0.0 else -1.0
                        else:
                            slip_sign = 1.0 if ((i + j + self.step_count // 25) % 2 == 0) else -1.0
                        slip_frac = 0.20 if self.contact_model == "hybrid" else 0.15
                        slip = slip_sign * slip_frac * push
                        ri.x -= tx * slip
                        ri.y -= ty * slip
                        rj.x += tx * slip
                        rj.y += ty * slip
                        if self.contact_model == "hybrid":
                            ri.yaw = _wrap_angle(ri.yaw - slip_sign * 0.4 * push)
                            rj.yaw = _wrap_angle(rj.yaw + slip_sign * 0.4 * push)

        # 4. Integrate ball with rolling friction + linear drag: dv/dt = -(a0 + c1 * v).
        prev_vx = self.ball.vx
        prev_vy = self.ball.vy
        speed = math.hypot(prev_vx, prev_vy)
        if speed > 1e-6:
            a0 = self.ball_friction_decel
            c1 = self.ball_linear_drag
            if c1 > 1e-9:
                decay = math.exp(-c1 * dt)
                new_speed = max(0.0, (speed + a0 / c1) * decay - a0 / c1)
            else:
                new_speed = max(0.0, speed - a0 * dt)
            scale = new_speed / speed
            self.ball.vx = prev_vx * scale
            self.ball.vy = prev_vy * scale
        else:
            prev_vx = 0.0
            prev_vy = 0.0
            self.ball.vx = 0.0
            self.ball.vy = 0.0

        prev_bx = self.ball.x
        prev_by = self.ball.y
        self.ball.x += 0.5 * (prev_vx + self.ball.vx) * dt
        self.ball.y += 0.5 * (prev_vy + self.ball.vy) * dt

        # 5. Resolve robot-ball collisions and track ball contacts.
        step_contacts: list[int] = list(self._pending_kick_contacts)
        self._pending_kick_contacts.clear()
        if self.contact_model == "cylinder":
            self._resolve_robot_ball_cylinder(robot_world_vels, step_contacts)
        elif self.contact_model == "dribble_impulse":
            self._resolve_robot_ball_dribble_impulse(robot_world_vels, dt, step_contacts)
        else:
            self._resolve_robot_ball_dual_foot(
                robot_world_vels,
                dt,
                step_contacts,
                restitution=(HYBRID_FOOT_RESTITUTION if self.contact_model == "hybrid" else DUAL_FOOT_RESTITUTION),
                angle_jitter_rad=(math.radians(12.0) if self.contact_model == "hybrid" else 0.0),
            )
        self.last_step_ball_contacts = step_contacts

        # 6. Resolve ball-goalpost and ball-net collisions.
        self._resolve_ball_goal_and_bounds(prev_bx, prev_by)

    def _resolve_robot_ball_cylinder(
        self, robot_world_vels: list[tuple[float, float]], step_contacts: list[int]
    ) -> None:
        rb_min_dist = self.robot_radius + self.ball.radius
        for robot, (rvx, rvy) in zip(self.robots, robot_world_vels, strict=True):
            dx = self.ball.x - robot.x
            dy = self.ball.y - robot.y
            dist = math.hypot(dx, dy)
            if dist < rb_min_dist:
                if robot.index not in step_contacts:
                    step_contacts.append(robot.index)
                nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
                self.ball.x = robot.x + nx * rb_min_dist
                self.ball.y = robot.y + ny * rb_min_dist
                rel_vn = (self.ball.vx - rvx) * nx + (self.ball.vy - rvy) * ny
                if rel_vn < 0.0:
                    impulse = -(1.0 + DEFAULT_ROBOT_BALL_RESTITUTION) * rel_vn
                    self.ball.vx += impulse * nx
                    self.ball.vy += impulse * ny

    def _resolve_robot_ball_dribble_impulse(
        self, robot_world_vels: list[tuple[float, float]], dt: float, step_contacts: list[int]
    ) -> None:
        rb_min_dist = DRIBBLE_IMPULSE_BALL_RADIUS + self.ball.radius
        for robot, (rvx, rvy) in zip(self.robots, robot_world_vels, strict=True):
            if robot.dribble_cooldown > 0.0:
                robot.dribble_cooldown = max(0.0, robot.dribble_cooldown - dt)
            dx = self.ball.x - robot.x
            dy = self.ball.y - robot.y
            dist = math.hypot(dx, dy)
            if dist < rb_min_dist:
                if robot.index not in step_contacts:
                    step_contacts.append(robot.index)
                nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
                self.ball.x = robot.x + nx * rb_min_dist
                self.ball.y = robot.y + ny * rb_min_dist
                r_speed = math.hypot(rvx, rvy)
                if r_speed >= 0.10 and robot.dribble_cooldown <= 0.0:
                    robot.dribble_cooldown = DRIBBLE_IMPULSE_COOLDOWN_S
                    # Calibrated to MuJoCo duel/dribble foot-strike speeds (med ~1.19 m/s, p75 ~1.88 m/s)
                    # and deflection angles (med ~34 deg).
                    scale = float(self._rng.normal(1.0, 0.25))
                    scale = 0.5 if scale < 0.5 else (1.8 if scale > 1.8 else scale)
                    tap_speed = max(1.15, 1.8 * r_speed) * scale
                    base_ang = math.atan2(ny, nx)
                    ang = base_ang + float(self._rng.normal(0.0, math.radians(28.0)))
                    self.ball.vx = tap_speed * math.cos(ang)
                    self.ball.vy = tap_speed * math.sin(ang)
                else:
                    rel_vn = (self.ball.vx - rvx) * nx + (self.ball.vy - rvy) * ny
                    if rel_vn < 0.0:
                        impulse = -(1.0 + DEFAULT_ROBOT_BALL_RESTITUTION) * rel_vn
                        self.ball.vx += impulse * nx
                        self.ball.vy += impulse * ny

    def _resolve_robot_ball_dual_foot(
        self,
        robot_world_vels: list[tuple[float, float]],
        dt: float,
        step_contacts: list[int],
        *,
        restitution: float,
        angle_jitter_rad: float,
    ) -> None:
        omega = math.tau * DUAL_FOOT_CADENCE_HZ
        fb_min_dist = DUAL_FOOT_RADIUS + self.ball.radius
        for robot, (rvx, rvy) in zip(self.robots, robot_world_vels, strict=True):
            move_mag = math.hypot(robot.cmd_vx, robot.cmd_vy) + 0.2 * abs(robot.cmd_wz)
            walking = move_mag > 0.05
            if walking:
                robot.gait_phase = (robot.gait_phase + omega * dt) % math.tau
                ax_raw = 0.10 * (robot.cmd_vx / 0.6)
                ax = -0.08 if ax_raw < -0.08 else (0.12 if ax_raw > 0.12 else ax_raw)
                if abs(ax) < 0.03:
                    ax = 0.03 if robot.cmd_vx >= 0.0 else -0.03
                ay_raw = 0.07 * (robot.cmd_vy / 0.5)
                ay = -0.07 if ay_raw < -0.07 else (0.07 if ay_raw > 0.07 else ay_raw)
            else:
                ax = 0.0
                ay = 0.0

            cos_y = math.cos(robot.yaw)
            sin_y = math.sin(robot.yaw)

            for side_sign, phase_off in ((1.0, 0.0), (-1.0, math.pi)):
                ph = robot.gait_phase + phase_off
                s_ph = math.sin(ph)
                c_ph = math.cos(ph)
                # Foot position in robot frame
                fx_l = DUAL_FOOT_X_BIAS + ax * s_ph
                fy_l = side_sign * DUAL_FOOT_Y_OFFSET + ay * s_ph
                # Foot world position
                fx_w = robot.x + cos_y * fx_l - sin_y * fy_l
                fy_w = robot.y + sin_y * fx_l + cos_y * fy_l

                dx = self.ball.x - fx_w
                dy = self.ball.y - fy_w
                dist = math.hypot(dx, dy)
                if dist < fb_min_dist:
                    if robot.index not in step_contacts:
                        step_contacts.append(robot.index)
                    nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
                    self.ball.x = fx_w + nx * fb_min_dist
                    self.ball.y = fy_w + ny * fb_min_dist

                    # Foot local velocity: body vel + swinging foot velocity + yaw cross term
                    if walking:
                        vfx_l = robot.cmd_vx + ax * omega * c_ph - robot.cmd_wz * fy_l
                        vfy_l = robot.cmd_vy + ay * omega * c_ph + robot.cmd_wz * fx_l
                        fvx_w = cos_y * vfx_l - sin_y * vfy_l
                        fvy_w = sin_y * vfx_l + cos_y * vfy_l
                    else:
                        fvx_w, fvy_w = rvx, rvy

                    if angle_jitter_rad > 0.0:
                        j_ang = float(self._rng.normal(0.0, angle_jitter_rad))
                        cj, sj = math.cos(j_ang), math.sin(j_ang)
                        nx, ny = cj * nx - sj * ny, sj * nx + cj * ny

                    rel_vn = (self.ball.vx - fvx_w) * nx + (self.ball.vy - fvy_w) * ny
                    if rel_vn < 0.0:
                        impulse = -(1.0 + restitution) * rel_vn
                        self.ball.vx += impulse * nx
                        self.ball.vy += impulse * ny

    def _resolve_ball_goal_and_bounds(self, prev_bx: float, prev_by: float) -> None:
        r = self.ball.radius

        # Front goal posts (circles)
        post_dist = r + GOAL_POST_RADIUS
        for px, py in self._goal_posts:
            dx = self.ball.x - px
            dy = self.ball.y - py
            dist = math.hypot(dx, dy)
            if dist < post_dist:
                nx, ny = (1.0, 0.0) if dist < 1e-6 else (dx / dist, dy / dist)
                self.ball.x = px + nx * post_dist
                self.ball.y = py + ny * post_dist
                vn = self.ball.vx * nx + self.ball.vy * ny
                if vn < 0.0:
                    self.ball.vx -= (1.0 + DEFAULT_POST_RESTITUTION) * vn * nx
                    self.ball.vy -= (1.0 + DEFAULT_POST_RESTITUTION) * vn * ny

        # Goal net interiors (back net and side nets catch goals cleanly)
        for sign in (1.0, -1.0):
            x_front = sign * self.field_half_x
            x_back = sign * (self.field_half_x + self.goal_depth)
            in_goal_x = (min(x_front, x_back) <= self.ball.x <= max(x_front, x_back)) or (
                min(x_front, x_back) <= prev_bx <= max(x_front, x_back)
            )
            if not in_goal_x:
                continue
            in_goal_mouth = abs(prev_by) <= self.goal_half_w - r
            if in_goal_mouth:
                # Inside goal: bounce off back net and inner side nets
                if sign > 0.0 and self.ball.x > x_back - r:
                    self.ball.x = x_back - r
                    self.ball.vx = -abs(self.ball.vx) * DEFAULT_NET_RESTITUTION
                elif sign < 0.0 and self.ball.x < x_back + r:
                    self.ball.x = x_back + r
                    self.ball.vx = abs(self.ball.vx) * DEFAULT_NET_RESTITUTION
                if self.ball.y > self.goal_half_w - r:
                    self.ball.y = self.goal_half_w - r
                    self.ball.vy = -abs(self.ball.vy) * DEFAULT_NET_RESTITUTION
                elif self.ball.y < -self.goal_half_w + r:
                    self.ball.y = -self.goal_half_w + r
                    self.ball.vy = abs(self.ball.vy) * DEFAULT_NET_RESTITUTION

        # Outer pitch boundaries
        max_bx = self.outer_half_x - r
        max_by = self.outer_half_y - r
        if self.ball.x > max_bx:
            self.ball.x = max_bx
            self.ball.vx = -abs(self.ball.vx) * DEFAULT_WALL_RESTITUTION
        elif self.ball.x < -max_bx:
            self.ball.x = -max_bx
            self.ball.vx = abs(self.ball.vx) * DEFAULT_WALL_RESTITUTION
        if self.ball.y > max_by:
            self.ball.y = max_by
            self.ball.vy = -abs(self.ball.vy) * DEFAULT_WALL_RESTITUTION
        elif self.ball.y < -max_by:
            self.ball.y = -max_by
            self.ball.vy = abs(self.ball.vy) * DEFAULT_WALL_RESTITUTION
