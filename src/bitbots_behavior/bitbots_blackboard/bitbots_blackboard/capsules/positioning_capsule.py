"""
This file calculates the positions and role assignments for a full team.
A single pure function `compute_formation(ball, field, n_players, params)` maps a
ball position to positions for every role (goalie, defenders, supporter, striker).
This function is designed to be smooth so that small changes in the ball or robot
positions do not result in sudden jumps in the calculated positions. This is
especially important because different robots may have slightly different worldviews
If the function wasn't smooth, the robots may not fill a particular role.

Note that there is one notable exception to this smoothness: The side on which the
supporter positions itself.

Core idea
---------
Everything keys off two vectors derived from the ball B and our goal centre G:

    to_ball = normalize(B - G)         # axis pointing from our goal out to the ball
    perp    = (-to_ball.y, to_ball.x)  # perpendicular to that axis

Defenders sit ON the axis (at a controlled depth from goal) and spread ALONG perp.
As the ball moves the axis rotates, so the same construction continuously morphs
from a horizontal defensive line (ball far/central) into a goal-line wall beside
the goalie (ball close & frontal). No special-casing -> automatically smooth.

A short pairwise-repulsion pass at the end enforces a minimum separation; it is
also what shoves the defenders sideways into clean flanking slots when they would
otherwise pile onto the goalie. This pass is intermix and concluded by a push away
from the ball if we need to keep our distance from it because the opponent has set ball.
"""

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, fields
from enum import StrEnum
from typing import TypedDict

import numpy as np
from bitbots_utils.utils import get_parameter_dict, get_parameters_from_other_node
from numpy.typing import NDArray
from scipy.optimize import linear_sum_assignment

from bitbots_blackboard.capsules import AbstractBlackboardCapsule, cached_capsule_function


class RobotAssignment(TypedDict):
    role: str
    goal_pose: NDArray[np.float64]


class Role(StrEnum):
    STRIKER = "striker"
    GOALIE = "goalie"
    DEFENDER = "defender"
    SUPPORTER = "supporter"

    DEFENDER_0 = "defender_0"
    DEFENDER_1 = "defender_1"
    DEFENDER_2 = "defender_2"
    DEFENDER_3 = "defender_3"
    DEFENDER_4 = "defender_4"
    DEFENDER_5 = "defender_5"
    DEFENDER_6 = "defender_6"


@dataclass
class Field:
    """Field geometry. Populated from the parameter blackboard in __init__."""

    length: float = 9.0  # x extent (own goal at -length/2, opp goal at +length/2)
    width: float = 6.0  # y extent
    goal_width: float = 1.5  # goal mouth
    margin: float = 0.3  # keep field players this far inside the touchlines


@dataclass
class Params:
    """Positioning params. Default values will be updated in __init__."""

    # goalie
    goalie_forward_distance: float = field(
        default=0.5,
        metadata={
            "bounds": (0.0, 2.0),
            "display_name": "Goalie Forward Distance",
            "__doc__": "how far the goalie comes out of the goal (dist from goal centre)",
        },
    )
    # defenders
    relative_defender_depth: float = field(
        default=0.5,
        metadata={
            "bounds": (0.1, 0.8),
            "display_name": "Relative Defender Depth",
            "__doc__": "Defender depth as a fraction of the ball-to-goal distance.",
        },
    )
    defender_depth_bias: float = field(
        default=0.0,
        metadata={
            "bounds": (-2.0, 3.0),
            "display_name": "Defender Depth Bias",
            "__doc__": "Additional forward or backward defender depth.",
        },
    )
    defender_min_depth: float = field(
        default=1.0,
        metadata={
            "bounds": (0.0, 2.0),
            "display_name": "Defender Minimum Depth",
            "__doc__": "Minimum defender depth from the goal.",
        },
    )
    defender_max_depth: float = field(
        default=4.5,
        metadata={
            "bounds": (2.0, 8.0),
            "display_name": "Defender Maximum Depth",
            "__doc__": "Maximum defender depth from the goal.",
        },
    )
    defender_to_goalie_depth: float = field(
        default=0.5,
        metadata={
            "bounds": (0.0, 2.0),
            "display_name": "Defender to Goalie Depth",
            "__doc__": "Minimum distance defenders stay ahead of the goalie.",
        },
    )
    standoff: float = field(
        default=1.0,
        metadata={
            "bounds": (0.0, 2.0),
            "display_name": "Standoff",
            "__doc__": "Minimum distance defenders stay goal-side of the ball.",
        },
    )
    defender_side_gap: float = field(
        default=1.0,
        metadata={
            "bounds": (0.5, 2.0),
            "display_name": "Defender Side Gap",
            "__doc__": "Lateral spacing between defenders when the ball is far from our goal.",
        },
    )
    defender_side_gap_close: float = field(
        default=0.5,
        metadata={
            "bounds": (0.2, 2.0),
            "display_name": "Defender Side Gap Near Goal",
            "__doc__": "Lateral spacing between defenders when the ball is at our goal.",
        },
    )
    solo_defender_side_gap: float = field(
        default=0.0,
        metadata={
            "bounds": (0.0, 2.0),
            "display_name": "Solo Defender Side Gap",
            "__doc__": "Lateral offset for a lone defender.",
        },
    )
    # supporter
    include_supporter: bool = field(
        default=False,
        metadata={"display_name": "Include Supporter", "__doc__": "Assign a supporter instead of an extra defender."},
    )
    supporter_forward_offset: float = field(
        default=1.0,
        metadata={
            "bounds": (0.0, 3.0),
            "display_name": "Supporter Forward Offset",
            "__doc__": "Distance the supporter sits in front of the ball toward the opponent goal.",
        },
    )
    supporter_side: float = field(
        default=1.0,
        metadata={
            "bounds": (0.0, 2.5),
            "display_name": "Supporter Side Offset",
            "__doc__": "Supporter lateral offset toward the centre.",
        },
    )
    relative_supporter_max_x: float = field(
        default=0.7,
        metadata={
            "bounds": (0.0, 4.2),
            "display_name": "Relative Supporter Maximum X",
            "__doc__": "Maximum supporter x position as a fraction of field length.",
        },
    )
    # striker
    striker_kick_offset: float = field(
        default=0.25,
        metadata={
            "bounds": (0.0, 2.0),
            "display_name": "Kick Offset",
            "__doc__": "Distance the striker stands behind the ball.",
        },
    )
    striker_post_margin: float = field(
        default=0.45,
        metadata={
            "bounds": (0.0, 1.3),
            "display_name": "Post Margin",
            "__doc__": "Safety margin inside each goal post for a straight shot.",
        },
    )
    striker_back_distance: float = field(
        default=0.5,
        metadata={
            "bounds": (0.0, 3.0),
            "display_name": "Back Distance",
            "__doc__": "Distance from the opponent goal within which an unaligned striker plays back.",
        },
    )
    # separation
    min_separation: float = field(
        default=1.0,
        metadata={
            "bounds": (0.3, 2.0),
            "display_name": "Minimum Separation",
            "__doc__": "Minimum desired separation between robots.",
        },
    )
    separation_iterations: int = field(
        default=8,
        metadata={"display_name": "Separation Iterations", "__doc__": "Number of separation relaxation iterations."},
    )
    # kick lane: keep teammates out of the corridor in front of the ball
    kick_clearance: float = field(
        default=0.7,
        metadata={
            "bounds": (0.0, 1.5),
            "display_name": "Kick Clearance",
            "__doc__": "Half-width of the cleared kick corridor.",
        },
    )
    kick_range: float = field(
        default=3.0,
        metadata={
            "bounds": (0.0, 5.0),
            "display_name": "Kick Range",
            "__doc__": "Distance the cleared kick corridor extends in front of the ball.",
        },
    )
    # opponent set play: keep all robots outside this radius
    opponent_set_play_clearance: float = field(
        default=1.0,
        metadata={
            "bounds": (0.1, 2.0),
            "display_name": "Opponent Set Play Clearance",
            "__doc__": "Distance robots keep from the ball during an opponent set play.",
        },
    )


class PositioningCapsule(AbstractBlackboardCapsule):
    """Decides and communicates the optimal positions, based on the game situation."""

    def __init__(self, node, blackboard):
        super().__init__(node, blackboard)

        parameters = get_parameters_from_other_node(
            self._node,
            "/parameter_blackboard",
            [
                "field.goal.width",
                "field.markings.penalty_area.size.x",
                "field.size.x",
                "field.size.y",
            ],
        )

        self.formation_config = get_parameter_dict(self._node, "formation")

        self._field = Field(
            length=parameters["field.size.x"],
            width=parameters["field.size.y"],
            goal_width=parameters["field.goal.width"],
        )
        self._params = Params()
        for param in fields(self._params):
            assert param.type in (float, int, bool)
            setattr(self._params, param.name, param.type(self.formation_config[param.name]))

        self._inner = InnerPositioningCapsule()

    # Cached capsule functions can not have parameters or side effects,
    # so we have two separate functions for normal and set play formation assignment,
    # that are cached separately.
    @cached_capsule_function
    def get_formation_assignment(self) -> dict[int, RobotAssignment]:
        return self._get_formation_assignment(set_play=False)

    @cached_capsule_function
    def get_set_play_formation_assignment(self) -> dict[int, RobotAssignment]:
        return self._get_formation_assignment(set_play=True)

    def get_own_role(self) -> Role:
        """Return the role of the robot with the own_id."""
        own_id = self._blackboard.gamestate.get_own_id()
        assignment = self.get_formation_assignment()
        return Role(assignment[own_id]["role"])

    def get_pass_goal(self) -> tuple[float, float] | None:
        """Return the nearest available teammate's position in the map frame.

        Only for testing we can add more usefull pass goals later
        """
        robot_x, robot_y, _ = self._blackboard.world_model.get_current_position()
        if not all(math.isfinite(value) for value in (robot_x, robot_y)):
            self._node.get_logger().error(
                "Cannot select pass target: invalid robot position", throttle_duration_sec=2.0
            )
            return None

        own_id = self._blackboard.gamestate.get_own_id()
        passive_ids = self._blackboard.team_data.get_id_of_passive_player()
        candidates = []
        for robot_id, pose in self._blackboard.team_data.get_robot_poses(include_own=False).items():
            if robot_id == own_id:
                continue
            x, y = pose[:2]
            if not all(math.isfinite(value) for value in (x, y)):
                self._node.get_logger().warn(
                    f"Ignoring pass receiver {robot_id}: invalid position", throttle_duration_sec=2.0
                )
                continue
            candidates.append((math.hypot(x - robot_x, y - robot_y), robot_id, x, y))

        if not candidates:
            self._node.get_logger().warn(
                "Waiting for a valid teammate position for passing", throttle_duration_sec=2.0
            )
            return None
        _, _, x, y = min(candidates)
        return x, y

    def _get_formation_assignment(self, set_play=False) -> dict[int, RobotAssignment]:
        ball_pose = self._blackboard.world_model.get_best_ball_point_stamped()
        ball = np.array([ball_pose.point.x, ball_pose.point.y])
        robot_poses = self._blackboard.team_data.get_robot_poses()
        passive_robot_ids = self._blackboard.team_data.get_id_of_passive_player()

        formation = self._inner._compute_formation(
            ball, self._field, len(robot_poses), self._params, opp_set_play=set_play
        )
        new_items = list(formation.items())
        ordered_jerseys = sorted(robot_poses.keys())
        old_poses = [robot_poses[j] for j in ordered_jerseys]
        # `_match_assignment` identifies robots by their index into `old_poses`, not by
        # jersey/robot id, so translate every passive robot id we know about into its index
        passive_indices = [ordered_jerseys.index(rid) for rid in passive_robot_ids if rid in ordered_jerseys]
        pairs = self._inner._match_assignment(ordered_jerseys, old_poses, new_items, ball, passive_indices)
        assignment: dict[int, RobotAssignment] = {
            ordered_jerseys[old_idx]: {"role": role, "goal_pose": new_pose} for old_idx, new_pose, role in pairs
        }
        if self.formation_config["pass_test_mode"] and not set_play:
            self._node.get_logger().warn(
                "Pass test formation active: only the striker approaches the ball; teammates hold their current poses",
                throttle_duration_sec=2.0,
            )
            return self._get_pass_test_formation_assignment(assignment, robot_poses)
        return assignment

    def _get_pass_test_formation_assignment(
        self, assignment: dict[int, RobotAssignment], robot_poses: dict[int, list[float]]
    ) -> dict[int, RobotAssignment]:
        """Keep the normal striker approach target and hold every other robot's current pose.

        Role selection is shared with the regular formation. Holding also preserves
        heading, so receivers do not turn to the ball during a pass test.
        """
        return {
            robot_id: {
                "role": target["role"],
                "goal_pose": target["goal_pose"].copy()
                if target["role"] == Role.STRIKER
                else np.array(robot_poses[robot_id], dtype=np.float64),
            }
            for robot_id, target in assignment.items()
        }


class InnerPositioningCapsule:
    """Pure & deterministic formation computation, independent of ROS and the rest of the system."""

    # --------------------------------------------------------------------------- #
    #  Helpers
    # --------------------------------------------------------------------------- #

    @staticmethod
    def _normalize(v: NDArray[np.float64], fallback: NDArray[np.float64] | None = None) -> NDArray[np.float64]:
        if fallback is None:
            fallback = np.array([1.0, 0.0])
        n = np.linalg.norm(v)
        return v / n if n > 1e-9 else fallback.copy()

    @staticmethod
    def _face(frm: NDArray[np.float64], to: NDArray[np.float64], fallback: float = 0.0) -> float:
        """Heading (rad) to look from `frm` toward `to`."""
        d = np.asarray(to) - np.asarray(frm)
        return float(np.arctan2(d[1], d[0])) if np.linalg.norm(d) > 1e-9 else fallback

    @staticmethod
    def _smoothstep(x: float, lo: float, hi: float) -> float:
        """C1 ramp from 0 (x<=lo) to 1 (x>=hi)."""
        if hi <= lo:
            return float(x >= hi)
        t = np.clip((x - lo) / (hi - lo), 0.0, 1.0)
        return float(t * t * (3 - 2 * t))

    @staticmethod
    def _wrap_to_pi(angle: float) -> float:
        """Wrap an angle (rad) into the signed range [-pi, pi)."""
        return float(math.remainder(angle, 2 * math.pi))

    @staticmethod
    def _angle_diff(a: float, b: float) -> float:
        """Smallest absolute angle between two headings (rad), in [0, pi]."""
        return abs(InnerPositioningCapsule._wrap_to_pi(a - b))

    @staticmethod
    def _clamp_field(p: NDArray[np.float64], fld: Field, margin: float | None = None) -> NDArray[np.float64]:
        """Clamp a point to the playable rectangle (continuous / C0)."""
        m = fld.margin if margin is None else margin
        return np.array(
            [
                np.clip(p[0], -fld.length / 2 + m, fld.length / 2 - m),
                np.clip(p[1], -fld.width / 2 + m, fld.width / 2 - m),
            ]
        )

    # --------------------------------------------------------------------------- #
    #  Role allocation
    # --------------------------------------------------------------------------- #

    @staticmethod
    def _allocate_roles(
        n: int,
        ball: NDArray[np.float64] | None = None,
        field: Field | None = None,
        include_supporter: bool = True,
    ) -> list[Role]:
        """Keep-priority as the count drops: striker > goalie > 1st defender > supporter
        > 2nd defender (and any further players are extra defenders).

        Equivalently, removing players one at a time drops: a defender, then the
        supporter, then the other defender, then the goalie.

        Short-handed (n < 5) with the ball in our own defensive third, the supporter
        is reassigned as an extra defender (note: this is a discrete role switch).

        When `include_supporter` is False, no supporter is allocated at all; its slot
        becomes an extra defender instead.
        """
        n_def = 0
        has_support = False
        if n >= 3:
            n_def += 1  # first defender
        if n >= 4:
            has_support = True  # supporter
        n_def += max(n - 4, 0)  # everyone past 4 is another defender

        if has_support and n < 5 and ball is not None and field is not None:
            own_third = -field.length / 2 + field.length / 3.0
            if ball[0] < own_third:
                has_support, n_def = False, n_def + 1

        # supporter disabled by config: reassign its slot as an extra defender
        if has_support and not include_supporter:
            has_support, n_def = False, n_def + 1

        roles = []
        if n >= 1:
            roles.append(Role.STRIKER)
        if n >= 2:
            roles.append(Role.GOALIE)
        roles += [Role(f"{Role.DEFENDER}_{i}") for i in range(n_def)]
        if has_support:
            roles.append(Role.SUPPORTER)
        return roles

    # --------------------------------------------------------------------------- #
    #  Separation / kick-lane clearance
    # --------------------------------------------------------------------------- #

    def _separate(
        self,
        positions: dict[Role, NDArray[np.float64]],
        field: Field,
        params: Params,
        ball: NDArray[np.float64] | None = None,
        aim: NDArray[np.float64] | None = None,
        clear_radius: float | None = None,
    ) -> None:
        """In-place relaxation: pairwise min-sep + clearing the striker's kick lane.

        Only the striker is a fixed anchor (it must reach the ball); everyone else,
        goalie included, gives way around it. In normal play the goalie is far from
        all teammates so it never moves; it only shifts off its line in the degenerate
        case where the ball sits right in the goal mouth. Continuous in the inputs,
        so small ball moves -> small position moves.

        `clear_radius` (opponent set play) is re-enforced at the *start* of every
        iteration, so the pairwise pass that follows always gets the last word and
        can re-separate robots that the clearance push just bunched together. A
        final clearance pass after the loop is the hard guarantee (it's a
        referee-enforced rule), even though separation wins within the loop."""
        fixed = {Role.STRIKER}
        names = list(positions.keys())
        sep = params.min_separation
        # model the kick corridor as a row of fixed repulsors along the aim, each with
        # keep-out radius kick_clearance: radial pushes are smooth (no side-flip teleport)
        lane_pts, perp = [], None
        if aim is not None and ball is not None:
            perp = np.array([-aim[1], aim[0]])
            step = max(params.kick_clearance * 0.7, 0.3)
            lane_pts = [np.asarray(ball) + s * aim for s in np.arange(step, params.kick_range + 1e-9, step)]
        for _ in range(params.separation_iterations):
            # enforce set-play clearance first so this iteration's pairwise pass gets the
            # last word - otherwise robots bunched by the clearance push in the final
            # iteration would have no chance to be re-separated
            if clear_radius is not None and ball is not None:
                self._clear_ball(positions, ball, clear_radius, field)
            disp = {n: np.zeros(2) for n in names}
            for i in range(len(names)):
                for j in range(i + 1, len(names)):
                    a, b = names[i], names[j]
                    diff = positions[a] - positions[b]
                    dist = np.linalg.norm(diff)
                    if dist < sep:
                        dirv = self._normalize(diff, np.array([0.0, 1.0]))
                        overlap = sep - dist
                        a_fixed, b_fixed = a in fixed, b in fixed
                        if a_fixed and b_fixed:
                            continue
                        if a_fixed:
                            disp[b] -= overlap * dirv
                        elif b_fixed:
                            disp[a] += overlap * dirv
                        else:
                            disp[a] += 0.5 * overlap * dirv
                            disp[b] -= 0.5 * overlap * dirv
            # push teammates out of the kick corridor in front of the ball
            for n in names:
                if n in fixed:
                    continue
                for lp in lane_pts:
                    diff = positions[n] - lp
                    dist = np.linalg.norm(diff)
                    if dist < params.kick_clearance:
                        dirv = self._normalize(diff, perp)  # exactly on the line -> step sideways
                        disp[n] += (params.kick_clearance - dist) * dirv
            for n in names:
                if n in fixed:
                    continue
                positions[n] = self._clamp_field(positions[n] + disp[n], field)
        # hard guarantee: the set-play clearance is a referee-enforced rule, so it always
        # wins in the end, even though separation gets the last word during the loop above
        if clear_radius is not None and ball is not None:
            self._clear_ball(positions, ball, clear_radius, field)

    def _clear_ball(
        self, positions: dict[Role, NDArray[np.float64]], ball: NDArray[np.float64], radius: float, field: Field
    ) -> None:
        """Push all robots to at least `radius` distance from `ball` (in-place)."""
        ball = np.asarray(ball)
        for name in positions:
            diff = positions[name] - ball
            dist = np.linalg.norm(diff)
            if dist < radius:
                dirv = self._normalize(diff, fallback=np.array([-1.0, 0.0]))
                positions[name] = self._clamp_field(ball + radius * dirv, field)

    # --------------------------------------------------------------------------- #
    #  Assignment
    # --------------------------------------------------------------------------- #

    def _match_assignment(
        self,
        player_ids: Sequence[int],
        old_poses: Sequence[list[float] | NDArray[np.float64]],
        new_items: list[tuple[str, NDArray[np.float64]]],
        ball: NDArray[np.float64] | tuple[float, float],
        passive_indices: list[int],
        angle_w: float = 0.3,
        striker_deadband: float = 0.2,
    ) -> list[tuple[int, NDArray[np.float64], str]]:
        """Assign physical robots (at `old_poses`) to the new target poses.
        The striker target goes to the robot with the lowest player number among all
        robots whose distance to the ball is within `striker_deadband` metres of the
        robot closest to the ball. Grouping the near-equidistant robots and breaking
        the tie on the player number keeps two robots from both deferring to each other
        when their ball-distance estimates disagree by a few centimetres. The rest are
        matched optimally (Hungarian) to minimize total cost = distance + angle_w *
        heading difference. Returns a list of (old_idx, new_pose, new_role) where
        old_idx is the index into `old_poses`.
        `player_ids`: player number of each robot, aligned with `old_poses`.
        `old_poses`: list of [x, y, theta]; `new_items`: list of (role, [x, y, theta]).
        `passive_indices`: indices into `old_poses` of robots that should not be assigned
        the striker role. Pass an empty list if there are no passive robots. If every
        robot is passive, the striker slot must still be filled, so a passive robot is
        assigned it anyway.
        """
        assert len(passive_indices) <= len(new_items), "more passive robots reported than robots to assign"
        assert len(player_ids) == len(old_poses), "player_ids must be aligned with old_poses"
        old_poses = [np.asarray(p) for p in old_poses]
        ball = np.asarray(ball)
        n = len(old_poses)
        # striker target -> chosen from the robots nearest the ball
        s_j = next(j for j, (r, _) in enumerate(new_items) if r == Role.STRIKER)
        # distance of every robot to the ball
        ball_dists = [float(np.linalg.norm(old_poses[i][:2] - ball)) for i in range(n)]
        # exclude passive robots from the striker choice, unless every robot is passive
        eligible = [i for i in range(n) if i not in passive_indices] or list(range(n))
        # treat every eligible robot within the deadband of the closest one as equally
        # close to the ball, then take the lowest player number as a deterministic
        # tie-break so both robots agree on who becomes striker
        closest_dist = min(ball_dists[i] for i in eligible)
        group = [i for i in eligible if ball_dists[i] <= closest_dist + striker_deadband]
        s_i = min(group, key=lambda i: player_ids[i])
        pairs = [(s_i, new_items[s_j][1], new_items[s_j][0])]
        rem_i = [i for i in range(n) if i != s_i]
        rem_j = [j for j in range(len(new_items)) if j != s_j]
        if rem_i:
            cost = np.empty((len(rem_i), len(rem_j)))
            for a, i in enumerate(rem_i):
                for b, j in enumerate(rem_j):
                    op, npose = old_poses[i], new_items[j][1]
                    cost[a, b] = np.linalg.norm(op[:2] - npose[:2]) + angle_w * self._angle_diff(op[2], npose[2])
            ri, ci = linear_sum_assignment(cost)
            for a, b in zip(ri, ci):
                i, j = rem_i[a], rem_j[b]
                pairs.append((i, new_items[j][1], new_items[j][0]))
        return pairs

    # --------------------------------------------------------------------------- #
    #  Formation computation
    # --------------------------------------------------------------------------- #

    def _compute_formation(
        self,
        ball: NDArray[np.float64] | tuple[float, float],
        field: Field,
        n_players: int,
        params: Params,
        opp_set_play: bool = False,
    ) -> dict[str, NDArray[np.float64]]:
        """Map a ball position -> {role: np.array([x, y, yaw])}. Pure & deterministic.

        yaw is in radians, z-up ROS convention (counter-clockwise from +x).
        To build a ROS PoseStamped use `quat_from_yaw(pose[2])` from
        `bitbots_utils.transforms` which returns a geometry_msgs/Quaternion in
        xyzw order (ROS/tf convention). Internally, transforms3d uses wxyz order;
        `bitbots_utils.transforms` handles the conversion.
        """
        b = np.asarray(ball)
        goal = np.array([-field.length / 2.0, 0.0])
        opp = np.array([+field.length / 2.0, 0.0])

        d = float(np.linalg.norm(b - goal))
        to_ball = self._normalize(b - goal)  # our-goal -> ball
        perp = np.array([-to_ball[1], to_ball[0]])

        roles = self._allocate_roles(
            n_players, b, field, include_supporter=params.include_supporter and not opp_set_play
        )
        out = {}
        head = {}  # role -> heading (rad); filled lazily, completed after separation
        kick_aim = None  # striker's kick direction; used to clear the kick lane

        # --- striker: stands behind the ball opposite the smoothly-chosen kick aim --- #
        if Role.STRIKER in roles:
            if opp_set_play:
                # park at the clearance boundary on the goal side, facing the ball
                dir_to_goal = self._normalize(goal - b, fallback=np.array([-1.0, 0.0]))
                out[Role.STRIKER] = self._clamp_field(b + params.opponent_set_play_clearance * dir_to_goal, field)
                # heading will be computed in the orientation pass (face ball)
            else:
                h = max(field.goal_width / 2 - params.striker_post_margin, 0.0)  # safe half-mouth
                # aim at the goal, target clamped into the safe mouth: this gives a straight
                # (+x) shot whenever the ball is aligned within the posts, angled otherwise
                target = np.array([opp[0], np.clip(b[1], -h, h)])
                aim_goal = self._normalize(target - b)
                # fallback: play back toward our side (field centre)
                aim_back = self._normalize(np.array([0.0, 0.0]) - b, fallback=np.array([-1.0, 0.0]))
                # blend to back-pass only when close to the opp goal AND not aligned
                near_goal = self._smoothstep(
                    b[0], opp[0] - params.striker_back_distance - 1.0, opp[0] - params.striker_back_distance
                )
                not_aligned = self._smoothstep(abs(b[1]), h, h + 1.0)
                w_back = near_goal * not_aligned
                # rotate the aim around the ball at constant angular rate (shortest path) so
                # the striker swings smoothly rather than whipping when the two aims oppose
                a0 = np.arctan2(aim_goal[1], aim_goal[0])
                a1 = np.arctan2(aim_back[1], aim_back[0])
                da = self._wrap_to_pi(a1 - a0)  # shortest signed turn
                ang = a0 + w_back * da
                aim = np.array([np.cos(ang), np.sin(ang)])
                out[Role.STRIKER] = b - params.striker_kick_offset * aim
                head[Role.STRIKER] = ang  # striker faces where it kicks
                kick_aim = aim

        # --- goalie: on the ball->goal axis, hugging the goal, clamped to the mouth -- #
        if Role.GOALIE in roles:
            g = goal + params.goalie_forward_distance * to_ball
            g = np.array(
                [
                    np.clip(g[0], -field.length / 2 + 0.05, -field.length / 2 + params.goalie_forward_distance),
                    np.clip(g[1], -field.goal_width / 2, field.goal_width / 2),
                ]
            )
            out[Role.GOALIE] = g

        # --- defenders: anchor on axis at push-up depth, spread along perp ---------- #
        defender_roles = [r for r in roles if r.startswith(Role.DEFENDER + "_")]
        m = len(defender_roles)
        if m > 0:
            depth = np.clip(
                params.relative_defender_depth * d + params.defender_depth_bias,  # push up + fwd/back bias
                params.defender_min_depth,
                params.defender_max_depth,
            )
            depth = min(depth, max(d - params.standoff, 0.0))  # stay goal-side of the ball
            # Stay ahead of the goalie
            depth = max(depth, params.goalie_forward_distance + params.defender_to_goalie_depth)
            anchor = goal + depth * to_ball
            if m == 1:
                # a single defender: shade to the centre side so it doesn't sit on the
                # striker<->goalie line (otherwise all three are collinear)
                side_dir = -1.0 if b[1] >= 0 else 1.0
                offsets = [params.solo_defender_side_gap * side_dir]
            else:
                # tighten the defender line as the ball nears our goal: full `gap` at the
                # centre circle (and beyond), shrinking smoothly to `gap_close` at the goal
                t = self._smoothstep(d, 0.0, field.length / 2.0)
                gap = params.defender_side_gap_close + t * (params.defender_side_gap - params.defender_side_gap_close)
                offsets = [(k - (m - 1) / 2.0) * gap for k in range(m)]
            for r, off in zip(defender_roles, offsets, strict=True):
                out[r] = self._clamp_field(anchor + off * perp, field)

        # --- supporter: slightly in front of the ball, kept inside the field -------- #
        if Role.SUPPORTER in roles:
            # always sit to the centre side of the ball; hard swap so it is never
            # directly in front of the striker, even when the ball is on the centre line
            side_dir = -1.0 if b[1] >= 0 else 1.0  # points toward y=0 (default: centre-ward)
            sup = b + np.array([params.supporter_forward_offset, params.supporter_side * side_dir])
            sup[0] = min(sup[0], field.length * params.relative_supporter_max_x)  # don't drift into the opponent corner
            out[Role.SUPPORTER] = self._clamp_field(sup, field)

        # --- min-separation repulsion + kick-lane clearance + set-play clearance -- #
        self._separate(
            out, field, params, b, kick_aim, clear_radius=params.opponent_set_play_clearance if opp_set_play else None
        )

        # --- orientations (computed from the final positions) --------------------- #
        for role, p in out.items():
            if role in head:
                continue  # striker already set (faces its kick aim)
            if role == Role.SUPPORTER:
                # face the bisector of (toward ball, toward opp goal): "watch both"
                bis = self._normalize(b - p) + self._normalize(opp - p)
                head[role] = self._face(np.zeros(2), bis, fallback=self._face(p, opp))
            else:
                head[role] = self._face(p, b)  # goalie, defenders (and the striker if opp_set_play) face the ball

        return {role: np.array([p[0], p[1], head[role]]) for role, p in out.items()}
