# Copyright (c) 2026 Hamburg Bit-Bots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Shared 2D geometric primitives for soccer field maps and 3D meshes."""

from dataclasses import dataclass
from enum import Enum
from typing import List, Mapping, Optional, Union

DEFAULT_CROSS_HALF_LENGTH_CM = 15.0


class MapTypes(Enum):
    """Supported soccer field map types."""

    LINE = 'line'
    POSTS = 'posts'
    FIELD_BOUNDARY = 'field_boundary'
    FIELD_FEATURES = 'field_features'
    CORNERS = 'corners'
    TCROSSINGS = 'tcrossings'
    CROSSES = 'crosses'


class MarkTypes(Enum):
    """Supported styles for center and penalty marks."""

    POINT = 'point'
    CROSS = 'cross'


class FieldFeatureStyles(Enum):
    """Supported rendering styles for field feature maps."""

    EXACT = 'exact'
    BLOB = 'blob'


@dataclass(frozen=True)
class LineSegment:
    """A stroked line segment in field-centered centimeters."""

    x0: float
    y0: float
    x1: float
    y1: float
    stroke_width: float


@dataclass(frozen=True)
class Rectangle:
    """
    A stroked axis-aligned rectangle in field-centered centimeters.

    ``skip_edge`` may be ``'left'``, ``'right'``, ``'bottom'``, or ``'top'`` when
    an edge coincides with an already-drawn line (such as the goal line), allowing
    3D mesh backends to avoid duplicate coplanar geometry.
    """

    x0: float
    y0: float
    x1: float
    y1: float
    stroke_width: float
    skip_edge: Optional[str] = None


@dataclass(frozen=True)
class Circle:
    """A stroked circle in field-centered centimeters."""

    cx: float
    cy: float
    radius: float
    stroke_width: float


@dataclass(frozen=True)
class FilledCircle:
    """A filled disk in field-centered centimeters."""

    cx: float
    cy: float
    radius: float


Primitive = Union[LineSegment, Rectangle, Circle, FilledCircle]


def _append_cross(
    primitives: List[Primitive],
    cx: float,
    cy: float,
    half_length: float,
    stroke_width: float,
) -> None:
    """Append vertical and horizontal segments forming a centered cross."""
    primitives.append(LineSegment(cx, cy - half_length, cx, cy + half_length, stroke_width))
    primitives.append(LineSegment(cx - half_length, cy, cx + half_length, cy, stroke_width))


def _append_mark(
    primitives: List[Primitive],
    cx: float,
    cy: float,
    mark_type: MarkTypes,
    stroke_width: float,
    cross_half_length: float,
) -> None:
    """Append a center or penalty mark according to ``mark_type``."""
    if mark_type == MarkTypes.POINT:
        primitives.append(FilledCircle(cx, cy, stroke_width * 2.0))
    elif mark_type == MarkTypes.CROSS:
        _append_cross(primitives, cx, cy, cross_half_length, stroke_width)
    else:
        raise NotImplementedError(f'Mark type {mark_type!r} not implemented')


def _require(parameters: Mapping[str, object], key: str) -> object:
    """Return a required parameter or raise an error naming the missing key."""
    if key not in parameters:
        raise ValueError(f"Missing required map generator parameter '{key}'.")
    return parameters[key]


def build_map_primitives(
    parameters: Mapping[str, object],
    *,
    map_type: Optional[Union[MapTypes, str]] = None,
    include_goal_back: Optional[bool] = None,
    cross_half_length_cm: float = DEFAULT_CROSS_HALF_LENGTH_CM,
) -> List[Primitive]:
    """
    Build the shared 2D geometric primitives for a soccer field map.

    All coordinates are expressed in centimeters centered on the field origin, with
    field length along X and field width along Y. Both the 2D raster generator and
    the 3D OBJ mesh exporter consume these primitives so field geometry is defined
    in a single place.

    Parameters
    ----------
    parameters : Mapping[str, object]
        Generator parameter dictionary using centimeters for linear dimensions.
    map_type : MapTypes or str or None, optional
        Override ``parameters['map_type']``.
    include_goal_back : bool or None, optional
        Override ``parameters['goal_back']`` for ``MapTypes.LINE``.
    cross_half_length_cm : float, optional
        Half-length of cross-shaped marks in centimeters.

    Returns
    -------
    list[Primitive]
        Ordered list of 2D geometric primitives describing the map.

    Raises
    ------
    ValueError
        If a required parameter is missing or has an invalid value.

    """
    raw_target = _require(parameters, 'map_type') if map_type is None else map_type
    target = raw_target if isinstance(raw_target, MapTypes) else MapTypes(raw_target)

    raw_mark = _require(parameters, 'mark_type')
    mark_type = raw_mark if isinstance(raw_mark, MarkTypes) else MarkTypes(raw_mark)

    raw_style = _require(parameters, 'field_feature_style')
    feature_style = (
        raw_style if isinstance(raw_style, FieldFeatureStyles) else FieldFeatureStyles(raw_style)
    )

    penalty_mark = bool(_require(parameters, 'penalty_mark'))
    center_point = bool(_require(parameters, 'center_point'))
    goal_back = (
        bool(_require(parameters, 'goal_back'))
        if include_goal_back is None
        else bool(include_goal_back)
    )

    stroke_width = float(_require(parameters, 'stroke_width'))
    field_length = float(_require(parameters, 'field_length'))
    field_width = float(_require(parameters, 'field_width'))
    goal_depth = float(_require(parameters, 'goal_depth'))
    goal_width = float(_require(parameters, 'goal_width'))
    goal_area_length = float(_require(parameters, 'goal_area_length'))
    goal_area_width = float(_require(parameters, 'goal_area_width'))
    penalty_mark_distance = float(_require(parameters, 'penalty_mark_distance'))
    center_circle_diameter = float(_require(parameters, 'center_circle_diameter'))
    border_strip_width = float(_require(parameters, 'border_strip_width'))
    penalty_area_length = float(_require(parameters, 'penalty_area_length'))
    penalty_area_width = float(_require(parameters, 'penalty_area_width'))
    field_feature_size = float(_require(parameters, 'field_feature_size'))
    cross_half_len = float(cross_half_length_cm)

    if field_length <= 0.0 or field_width <= 0.0:
        raise ValueError(
            f'Field dimensions must be positive (got length={field_length}, width={field_width}).'
        )
    if stroke_width <= 0.0:
        raise ValueError(f'stroke_width must be positive (got {stroke_width}).')
    for name, val in (
        ('goal_depth', goal_depth),
        ('goal_width', goal_width),
        ('goal_area_length', goal_area_length),
        ('goal_area_width', goal_area_width),
        ('penalty_mark_distance', penalty_mark_distance),
        ('center_circle_diameter', center_circle_diameter),
        ('border_strip_width', border_strip_width),
        ('penalty_area_length', penalty_area_length),
        ('penalty_area_width', penalty_area_width),
        ('field_feature_size', field_feature_size),
        ('cross_half_length_cm', cross_half_len),
    ):
        if val < 0.0:
            raise ValueError(f'{name} must be non-negative (got {val}).')

    half_l = field_length / 2.0
    half_w = field_width / 2.0
    ga_half_w = goal_area_width / 2.0
    pa_half_w = penalty_area_width / 2.0
    goal_half_w = goal_width / 2.0
    pen_x = half_l - penalty_mark_distance

    primitives: List[Primitive] = []

    if target == MapTypes.LINE:
        # Field perimeter and halfway line
        primitives.append(Rectangle(-half_l, -half_w, half_l, half_w, stroke_width))
        primitives.append(LineSegment(0.0, -half_w, 0.0, half_w, stroke_width))

        # Center circle
        if center_circle_diameter > 0.0:
            primitives.append(Circle(0.0, 0.0, center_circle_diameter / 2.0, stroke_width))

        # Center and penalty marks
        if center_point:
            _append_mark(primitives, 0.0, 0.0, mark_type, stroke_width, cross_half_len)
        if penalty_mark:
            _append_mark(primitives, -pen_x, 0.0, mark_type, stroke_width, cross_half_len)
            _append_mark(primitives, pen_x, 0.0, mark_type, stroke_width, cross_half_len)

        # Goal areas (goal-line edge coincides with perimeter)
        if goal_area_length > 0.0 and goal_area_width > 0.0:
            primitives.append(
                Rectangle(
                    -half_l, -ga_half_w, -half_l + goal_area_length, ga_half_w,
                    stroke_width, skip_edge='left',
                )
            )
            primitives.append(
                Rectangle(
                    half_l - goal_area_length, -ga_half_w, half_l, ga_half_w,
                    stroke_width, skip_edge='right',
                )
            )

        # Penalty areas (goal-line edge coincides with perimeter)
        if penalty_area_length > 0.0 and penalty_area_width > 0.0:
            primitives.append(
                Rectangle(
                    -half_l, -pa_half_w, -half_l + penalty_area_length, pa_half_w,
                    stroke_width, skip_edge='left',
                )
            )
            primitives.append(
                Rectangle(
                    half_l - penalty_area_length, -pa_half_w, half_l, pa_half_w,
                    stroke_width, skip_edge='right',
                )
            )

        # Optional goal back areas behind the goal lines
        if goal_back and goal_depth > 0.0 and goal_width > 0.0:
            primitives.append(
                Rectangle(
                    -half_l - goal_depth, -goal_half_w, -half_l, goal_half_w,
                    stroke_width, skip_edge='right',
                )
            )
            primitives.append(
                Rectangle(
                    half_l, -goal_half_w, half_l + goal_depth, goal_half_w,
                    stroke_width, skip_edge='left',
                )
            )

    if target == MapTypes.POSTS:
        post_radius = stroke_width * 2.0
        for x_post in (-half_l, half_l):
            for y_post in (goal_half_w, -goal_half_w):
                primitives.append(FilledCircle(x_post, y_post, post_radius))

    if target == MapTypes.FIELD_BOUNDARY:
        primitives.append(
            Rectangle(
                -half_l - border_strip_width,
                -half_w - border_strip_width,
                half_l + border_strip_width,
                half_w + border_strip_width,
                stroke_width,
            )
        )

    if target in (MapTypes.CORNERS, MapTypes.FIELD_FEATURES):
        outline_corners = (
            (-half_l, -half_w, 1.0, 1.0),
            (-half_l, half_w, 1.0, -1.0),
            (half_l, -half_w, -1.0, 1.0),
            (half_l, half_w, -1.0, -1.0),
        )
        goal_area_corners = (
            (-half_l + goal_area_length, -ga_half_w, -1.0, 1.0),
            (-half_l + goal_area_length, ga_half_w, -1.0, -1.0),
            (half_l - goal_area_length, -ga_half_w, 1.0, 1.0),
            (half_l - goal_area_length, ga_half_w, 1.0, -1.0),
        )
        if feature_style == FieldFeatureStyles.EXACT:
            for cx, cy, dx, dy in (*outline_corners, *goal_area_corners):
                primitives.append(
                    LineSegment(cx, cy, cx, cy + dy * field_feature_size, stroke_width)
                )
                primitives.append(
                    LineSegment(cx, cy, cx + dx * field_feature_size, cy, stroke_width)
                )
        elif feature_style == FieldFeatureStyles.BLOB:
            for cx, cy, _, _ in (*outline_corners, *goal_area_corners):
                primitives.append(FilledCircle(cx, cy, field_feature_size))

    if target in (MapTypes.TCROSSINGS, MapTypes.FIELD_FEATURES):
        half_feat = field_feature_size / 2.0
        goal_area_ts = (
            (-half_l, -ga_half_w, 1.0),
            (-half_l, ga_half_w, 1.0),
            (half_l, -ga_half_w, -1.0),
            (half_l, ga_half_w, -1.0),
        )
        sideline_ts = (
            (0.0, -half_w, 1.0),
            (0.0, half_w, -1.0),
        )
        if feature_style == FieldFeatureStyles.EXACT:
            for tx, ty, dx in goal_area_ts:
                primitives.append(
                    LineSegment(tx, ty - half_feat, tx, ty + half_feat, stroke_width)
                )
                primitives.append(
                    LineSegment(tx, ty, tx + dx * field_feature_size, ty, stroke_width)
                )
            for tx, ty, dy in sideline_ts:
                primitives.append(
                    LineSegment(tx - half_feat, ty, tx + half_feat, ty, stroke_width)
                )
                primitives.append(
                    LineSegment(tx, ty, tx, ty + dy * field_feature_size, stroke_width)
                )
        elif feature_style == FieldFeatureStyles.BLOB:
            for tx, ty, _ in goal_area_ts:
                primitives.append(FilledCircle(tx, ty, field_feature_size))
            for tx, ty, _ in sideline_ts:
                primitives.append(FilledCircle(tx, ty, field_feature_size))

    if target in (MapTypes.CROSSES, MapTypes.FIELD_FEATURES):
        cross_points = []
        if penalty_mark:
            cross_points.extend([(-pen_x, 0.0), (pen_x, 0.0)])
        if center_point:
            cross_points.append((0.0, 0.0))
        cross_points.extend([
            (0.0, -center_circle_diameter),
            (0.0, center_circle_diameter),
        ])
        if feature_style == FieldFeatureStyles.EXACT:
            half_feat = field_feature_size / 2.0
            for cx, cy in cross_points:
                _append_cross(primitives, cx, cy, half_feat, stroke_width)
        elif feature_style == FieldFeatureStyles.BLOB:
            for cx, cy in cross_points:
                primitives.append(FilledCircle(cx, cy, field_feature_size))

    return primitives
