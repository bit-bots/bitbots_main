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

"""Tessellate shared 2D soccer field primitives into 3D Wavefront OBJ meshes."""

import math
from pathlib import Path
from typing import Mapping, Optional, Sequence, Tuple, Union

from soccer_field_map_generator.primitives import (
    build_map_primitives,
    Circle,
    DEFAULT_CROSS_HALF_LENGTH_CM,
    FilledCircle,
    LineSegment,
    MapTypes,
    Primitive,
    Rectangle,
)

CM_TO_METERS = 0.01
DEFAULT_CIRCLE_SEGMENTS = 64
DEFAULT_MARK_SEGMENTS = 24

Vertex = Tuple[float, float, float]
Face = Tuple[int, int, int]


def _add_rect(
    vertices: list,
    faces: list,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    z: float,
) -> None:
    """Append an axis-aligned rectangle as two counter-clockwise (+Z) triangles."""
    if x1 <= x0 or y1 <= y0:
        return
    base = len(vertices)
    vertices.extend([
        (x0, y0, z),
        (x1, y0, z),
        (x1, y1, z),
        (x0, y1, z),
    ])
    faces.append((base, base + 1, base + 2))
    faces.append((base, base + 2, base + 3))


def _add_segment(
    vertices: list,
    faces: list,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    width: float,
    z: float,
) -> None:
    """Append an arbitrarily oriented stroked line segment as a (+Z) quad."""
    dx = x1 - x0
    dy = y1 - y0
    length = math.hypot(dx, dy)
    if length <= 0.0 or width <= 0.0:
        return
    half_w = width / 2.0
    nx = -dy / length * half_w
    ny = dx / length * half_w

    base = len(vertices)
    vertices.extend([
        (x0 - nx, y0 - ny, z),
        (x1 - nx, y1 - ny, z),
        (x1 + nx, y1 + ny, z),
        (x0 + nx, y0 + ny, z),
    ])
    faces.append((base, base + 1, base + 2))
    faces.append((base, base + 2, base + 3))


def _add_stroked_rectangle(
    vertices: list,
    faces: list,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    width: float,
    z: float,
    skip_edge: Optional[str] = None,
) -> None:
    """Append a 4-sided (or 3-sided when skip_edge is set) non-overlapping box."""
    x_lo, x_hi = (x0, x1) if x0 <= x1 else (x1, x0)
    y_lo, y_hi = (y0, y1) if y0 <= y1 else (y1, y0)
    half_w = width / 2.0

    if skip_edge is None:
        _add_rect(vertices, faces, x_lo - half_w, x_hi + half_w, y_hi - half_w, y_hi + half_w, z)
        _add_rect(vertices, faces, x_lo - half_w, x_hi + half_w, y_lo - half_w, y_lo + half_w, z)
        _add_rect(vertices, faces, x_lo - half_w, x_lo + half_w, y_lo + half_w, y_hi - half_w, z)
        _add_rect(vertices, faces, x_hi - half_w, x_hi + half_w, y_lo + half_w, y_hi - half_w, z)
    elif skip_edge == 'left':
        _add_rect(vertices, faces, x_hi - half_w, x_hi + half_w, y_lo - half_w, y_hi + half_w, z)
        _add_rect(vertices, faces, x_lo + half_w, x_hi - half_w, y_hi - half_w, y_hi + half_w, z)
        _add_rect(vertices, faces, x_lo + half_w, x_hi - half_w, y_lo - half_w, y_lo + half_w, z)
    elif skip_edge == 'right':
        _add_rect(vertices, faces, x_lo - half_w, x_lo + half_w, y_lo - half_w, y_hi + half_w, z)
        _add_rect(vertices, faces, x_lo + half_w, x_hi - half_w, y_hi - half_w, y_hi + half_w, z)
        _add_rect(vertices, faces, x_lo + half_w, x_hi - half_w, y_lo - half_w, y_lo + half_w, z)
    elif skip_edge == 'bottom':
        _add_rect(vertices, faces, x_lo - half_w, x_hi + half_w, y_hi - half_w, y_hi + half_w, z)
        _add_rect(vertices, faces, x_lo - half_w, x_lo + half_w, y_lo + half_w, y_hi - half_w, z)
        _add_rect(vertices, faces, x_hi - half_w, x_hi + half_w, y_lo + half_w, y_hi - half_w, z)
    elif skip_edge == 'top':
        _add_rect(vertices, faces, x_lo - half_w, x_hi + half_w, y_lo - half_w, y_lo + half_w, z)
        _add_rect(vertices, faces, x_lo - half_w, x_lo + half_w, y_lo + half_w, y_hi - half_w, z)
        _add_rect(vertices, faces, x_hi - half_w, x_hi + half_w, y_lo + half_w, y_hi - half_w, z)
    else:
        raise ValueError(f'Unsupported skip_edge value: {skip_edge!r}')


def _add_annulus(
    vertices: list,
    faces: list,
    cx: float,
    cy: float,
    inner_r: float,
    outer_r: float,
    z: float,
    segments: int,
) -> None:
    """Append a flat ring centered at (cx, cy) with counter-clockwise (+Z) winding."""
    if outer_r <= 0.0:
        return
    if inner_r <= 0.0:
        _add_disk(vertices, faces, cx, cy, outer_r, z, segments)
        return

    base = len(vertices)
    step = 2.0 * math.pi / segments
    for i in range(segments):
        angle = i * step
        cos_a = math.cos(angle)
        sin_a = math.sin(angle)
        vertices.append((cx + inner_r * cos_a, cy + inner_r * sin_a, z))
        vertices.append((cx + outer_r * cos_a, cy + outer_r * sin_a, z))

    for i in range(segments):
        next_i = (i + 1) % segments
        in_cur = base + 2 * i
        out_cur = in_cur + 1
        in_next = base + 2 * next_i
        out_next = in_next + 1
        faces.append((in_cur, out_cur, out_next))
        faces.append((in_cur, out_next, in_next))


def _add_disk(
    vertices: list,
    faces: list,
    cx: float,
    cy: float,
    radius: float,
    z: float,
    segments: int,
) -> None:
    """Append a flat filled disk centered at (cx, cy) with counter-clockwise (+Z) winding."""
    if radius <= 0.0:
        return
    center_idx = len(vertices)
    vertices.append((cx, cy, z))
    rim_base = len(vertices)
    step = 2.0 * math.pi / segments
    for i in range(segments):
        angle = i * step
        vertices.append((cx + radius * math.cos(angle), cy + radius * math.sin(angle), z))
    for i in range(segments):
        next_i = (i + 1) % segments
        faces.append((center_idx, rim_base + i, rim_base + next_i))


def primitives_to_mesh(
    primitives: Sequence[Primitive],
    *,
    z_offset: float = 0.0,
    circle_segments: int = DEFAULT_CIRCLE_SEGMENTS,
    mark_segments: int = DEFAULT_MARK_SEGMENTS,
    scale: float = CM_TO_METERS,
) -> Tuple[list, list]:
    """
    Tessellate 2D field primitives into a planar 3D triangle mesh facing +Z.

    Parameters
    ----------
    primitives : Sequence[Primitive]
        2D geometric primitives produced by ``build_map_primitives``.
    z_offset : float, optional
        Vertical height in output units for all mesh vertices.
    circle_segments : int, optional
        Number of angular segments used for stroked circles.
    mark_segments : int, optional
        Number of angular segments used for filled circular disks.
    scale : float, optional
        Linear scale factor from primitive units (cm) to mesh units (meters).

    Returns
    -------
    tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]
        ``(vertices, faces)`` with 0-based vertex indices in ``faces``.

    """
    if circle_segments < 3:
        raise ValueError(f'circle_segments must be at least 3 (got {circle_segments}).')
    if mark_segments < 3:
        raise ValueError(f'mark_segments must be at least 3 (got {mark_segments}).')
    if scale <= 0.0:
        raise ValueError(f'scale must be positive (got {scale}).')

    z = float(z_offset)
    vertices: list = []
    faces: list = []

    for prim in primitives:
        if isinstance(prim, LineSegment):
            _add_segment(
                vertices,
                faces,
                prim.x0 * scale,
                prim.y0 * scale,
                prim.x1 * scale,
                prim.y1 * scale,
                prim.stroke_width * scale,
                z,
            )
        elif isinstance(prim, Rectangle):
            _add_stroked_rectangle(
                vertices,
                faces,
                prim.x0 * scale,
                prim.y0 * scale,
                prim.x1 * scale,
                prim.y1 * scale,
                prim.stroke_width * scale,
                z,
                skip_edge=prim.skip_edge,
            )
        elif isinstance(prim, Circle):
            half_w = prim.stroke_width * scale / 2.0
            radius = prim.radius * scale
            _add_annulus(
                vertices,
                faces,
                prim.cx * scale,
                prim.cy * scale,
                max(0.0, radius - half_w),
                radius + half_w,
                z,
                circle_segments,
            )
        elif isinstance(prim, FilledCircle):
            _add_disk(
                vertices,
                faces,
                prim.cx * scale,
                prim.cy * scale,
                prim.radius * scale,
                z,
                mark_segments,
            )
        else:
            raise TypeError(f'Unsupported primitive: {prim!r}')

    return vertices, faces


def generate_line_mesh(
    parameters: Mapping[str, object],
    *,
    z_offset: float = 0.0,
    circle_segments: int = DEFAULT_CIRCLE_SEGMENTS,
    mark_segments: int = DEFAULT_MARK_SEGMENTS,
    include_goal_back: Optional[bool] = None,
    cross_half_length_cm: float = DEFAULT_CROSS_HALF_LENGTH_CM,
) -> Tuple[list, list]:
    """
    Generate a planar triangle mesh of soccer field lines in meters.

    The mesh is built from the same ``build_map_primitives`` layout used by the
    2D raster generator, centered on the field origin with field length along X,
    field width along Y, and counter-clockwise triangle winding facing +Z.

    Parameters
    ----------
    parameters : Mapping[str, object]
        Generator parameter dictionary using centimeters for linear dimensions.
    z_offset : float, optional
        Vertical height in meters for all mesh vertices.
    circle_segments : int, optional
        Number of angular segments used to approximate the center circle.
    mark_segments : int, optional
        Number of angular segments used for circular point marks.
    include_goal_back : bool or None, optional
        Override whether to include lines behind the goals. When None, follows
        ``parameters['goal_back']``.
    cross_half_length_cm : float, optional
        Half-length of cross-shaped marks in centimeters.

    Returns
    -------
    tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]
        ``(vertices, faces)`` with 0-based vertex indices in ``faces``.

    """
    primitives = build_map_primitives(
        parameters,
        map_type=MapTypes.LINE,
        include_goal_back=include_goal_back,
        cross_half_length_cm=cross_half_length_cm,
    )
    return primitives_to_mesh(
        primitives,
        z_offset=z_offset,
        circle_segments=circle_segments,
        mark_segments=mark_segments,
    )


def format_obj(
    vertices: Sequence[Vertex],
    faces: Sequence[Face],
    *,
    object_name: str = 'field_lines',
) -> str:
    """Serialize vertices and 0-based triangle faces to Wavefront OBJ text."""
    lines = [
        '# Generated by soccer_field_map_generator',
        f'o {object_name}',
        'vn 0.000000 0.000000 1.000000',
    ]
    for x, y, z in vertices:
        lines.append(f'v {x:.6f} {y:.6f} {z:.6f}')
    for a, b, c in faces:
        lines.append(f'f {a + 1}//1 {b + 1}//1 {c + 1}//1')
    return '\n'.join(lines) + '\n'


def generate_line_mesh_obj(
    parameters: Mapping[str, object],
    *,
    z_offset: float = 0.0,
    circle_segments: int = DEFAULT_CIRCLE_SEGMENTS,
    mark_segments: int = DEFAULT_MARK_SEGMENTS,
    include_goal_back: Optional[bool] = None,
    cross_half_length_cm: float = DEFAULT_CROSS_HALF_LENGTH_CM,
    object_name: str = 'field_lines',
) -> str:
    """Generate Wavefront OBJ text for the soccer field line markings."""
    vertices, faces = generate_line_mesh(
        parameters,
        z_offset=z_offset,
        circle_segments=circle_segments,
        mark_segments=mark_segments,
        include_goal_back=include_goal_back,
        cross_half_length_cm=cross_half_length_cm,
    )
    return format_obj(vertices, faces, object_name=object_name)


def write_line_mesh_obj(
    output_path: Union[str, Path],
    parameters: Mapping[str, object],
    *,
    z_offset: float = 0.0,
    circle_segments: int = DEFAULT_CIRCLE_SEGMENTS,
    mark_segments: int = DEFAULT_MARK_SEGMENTS,
    include_goal_back: Optional[bool] = None,
    cross_half_length_cm: float = DEFAULT_CROSS_HALF_LENGTH_CM,
    object_name: str = 'field_lines',
) -> Path:
    """Generate and write a Wavefront OBJ file of the soccer field line markings."""
    out = Path(output_path)
    obj_text = generate_line_mesh_obj(
        parameters,
        z_offset=z_offset,
        circle_segments=circle_segments,
        mark_segments=mark_segments,
        include_goal_back=include_goal_back,
        cross_half_length_cm=cross_half_length_cm,
        object_name=object_name,
    )
    out.write_text(obj_text, encoding='utf-8')
    return out
