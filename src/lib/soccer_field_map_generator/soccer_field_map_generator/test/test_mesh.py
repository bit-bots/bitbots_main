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

"""Tests for Wavefront OBJ soccer field line mesh generation."""

import math

import pytest
from soccer_field_map_generator import cli
from soccer_field_map_generator.mesh import (
    format_obj,
    generate_line_mesh,
    generate_line_mesh_obj,
    primitives_to_mesh,
    write_line_mesh_obj,
)
from soccer_field_map_generator.primitives import LineSegment
import yaml


def _sample_parameters(**overrides):
    params = {
        'map_type': 'line',
        'penalty_mark': True,
        'center_point': True,
        'goal_back': True,
        'stroke_width': 5,
        'field_length': 900,
        'field_width': 600,
        'goal_depth': 75,
        'goal_width': 185,
        'goal_area_length': 100,
        'goal_area_width': 300,
        'penalty_mark_distance': 150,
        'center_circle_diameter': 150,
        'border_strip_width': 100,
        'penalty_area_length': 200,
        'penalty_area_width': 400,
        'field_feature_size': 10,
        'mark_type': 'cross',
        'field_feature_style': 'exact',
        'distance_map': False,
        'distance_decay': 0.0,
        'invert': True,
    }
    params.update(overrides)
    return params


def test_line_mesh_bounds_and_upward_winding():
    """Verify field bounds, z offset, and positive-Z winding for every triangle."""
    vertices, faces = generate_line_mesh(
        _sample_parameters(),
        z_offset=0.002,
        include_goal_back=False,
    )
    assert len(vertices) > 0
    assert len(faces) > 0

    xs = [v[0] for v in vertices]
    ys = [v[1] for v in vertices]
    zs = [v[2] for v in vertices]

    # Field is 9m x 6m with 0.05m stroke -> half-extents + half-stroke = 4.525m x 3.025m
    assert math.isclose(min(xs), -4.525, abs_tol=1e-6)
    assert math.isclose(max(xs), 4.525, abs_tol=1e-6)
    assert math.isclose(min(ys), -3.025, abs_tol=1e-6)
    assert math.isclose(max(ys), 3.025, abs_tol=1e-6)
    assert all(math.isclose(z, 0.002, abs_tol=1e-9) for z in zs)

    # Every triangle must have positive area and +Z normal
    for a, b, c in faces:
        ax, ay, _ = vertices[a]
        bx, by, _ = vertices[b]
        cx, cy, _ = vertices[c]
        cross_z = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        assert cross_z > 0.0


def test_goal_back_toggle_controls_extent_beyond_goal_line():
    """Verify include_goal_back controls whether lines extend behind the goal line."""
    verts_with, _ = generate_line_mesh(_sample_parameters(goal_back=True))
    verts_without, _ = generate_line_mesh(
        _sample_parameters(goal_back=True),
        include_goal_back=False,
    )
    assert math.isclose(max(v[0] for v in verts_with), 4.5 + 0.75 + 0.025, abs_tol=1e-6)
    assert math.isclose(max(v[0] for v in verts_without), 4.5 + 0.025, abs_tol=1e-6)


def test_diagonal_line_segment_tessellation():
    """Verify arbitrary non-axis-aligned LineSegment primitives tessellate with +Z winding."""
    vertices, faces = primitives_to_mesh([LineSegment(0.0, 0.0, 300.0, 400.0, 10.0)])
    assert len(vertices) == 4
    assert len(faces) == 2
    total_area = 0.0
    for a, b, c in faces:
        ax, ay, _ = vertices[a]
        bx, by, _ = vertices[b]
        cx, cy, _ = vertices[c]
        cross_z = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        assert cross_z > 0.0
        total_area += 0.5 * cross_z
    # 5 m long x 0.10 m wide = 0.50 m^2
    assert math.isclose(total_area, 0.50, abs_tol=1e-6)


def test_point_marks_and_zero_penalty_area():
    """Verify point marks and fields without a penalty area (e.g. lab fields) work."""
    vertices, faces = generate_line_mesh(
        _sample_parameters(
            mark_type='point',
            penalty_area_length=0,
            penalty_area_width=0,
            goal_back=False,
        ),
        circle_segments=32,
        mark_segments=16,
    )
    assert len(vertices) > 0
    assert len(faces) > 0
    for a, b, c in faces:
        ax, ay, _ = vertices[a]
        bx, by, _ = vertices[b]
        cx, cy, _ = vertices[c]
        assert (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) > 0.0


def test_obj_serialization_and_file_write(tmp_path):
    """Verify OBJ formatting uses valid 1-based vertex indices and writes cleanly."""
    vertices, faces = generate_line_mesh(_sample_parameters(), include_goal_back=False)
    obj_text = format_obj(vertices, faces, object_name='test_lines')
    assert obj_text == generate_line_mesh_obj(
        _sample_parameters(),
        include_goal_back=False,
        object_name='test_lines',
    )

    v_lines = [line for line in obj_text.splitlines() if line.startswith('v ')]
    f_lines = [line for line in obj_text.splitlines() if line.startswith('f ')]
    assert len(v_lines) == len(vertices)
    assert len(f_lines) == len(faces)

    for f_line in f_lines:
        indices = [int(tok.split('//')[0]) for tok in f_line.split()[1:]]
        assert len(indices) == 3
        assert all(1 <= idx <= len(vertices) for idx in indices)

    out_path = write_line_mesh_obj(tmp_path / 'lines.obj', _sample_parameters())
    assert out_path.is_file()
    written = out_path.read_text(encoding='utf-8')
    assert written.startswith('# Generated by soccer_field_map_generator')


@pytest.mark.parametrize(
    'overrides,kwargs',
    [
        ({'field_length': 0}, {}),
        ({'field_width': -100}, {}),
        ({'stroke_width': 0}, {}),
        ({'goal_area_length': -10}, {}),
        ({'mark_type': 'invalid'}, {}),
        ({}, {'circle_segments': 2}),
        ({}, {'mark_segments': 2}),
    ],
)
def test_invalid_parameters_raise_value_error(overrides, kwargs):
    """Verify invalid dimensions or segment counts fail loudly."""
    with pytest.raises(ValueError):
        generate_line_mesh(_sample_parameters(**overrides), **kwargs)


def test_cli_exports_obj_mesh_and_rejects_metadata(tmp_path):
    """Verify CLI exports .obj meshes with options and rejects --metadata for .obj."""
    cfg_path = tmp_path / 'config.yaml'
    cfg_path.write_text(
        yaml.safe_dump(
            {
                'header': {'version': '1.0', 'type': 'map_generator_config'},
                'parameters': _sample_parameters(goal_back=True),
            },
            sort_keys=False,
        ),
        encoding='utf-8',
    )

    out_obj = tmp_path / 'field_lines.obj'
    cli.main([
        str(out_obj),
        str(cfg_path),
        '--no-goal-back',
        '--mesh-z-offset',
        '0.001',
        '--circle-segments',
        '32',
    ])
    assert out_obj.is_file()
    v_coords = [
        tuple(float(tok) for tok in line.split()[1:])
        for line in out_obj.read_text(encoding='utf-8').splitlines()
        if line.startswith('v ')
    ]
    assert len(v_coords) > 0
    assert math.isclose(max(v[0] for v in v_coords), 4.525, abs_tol=1e-6)
    assert all(math.isclose(v[2], 0.001, abs_tol=1e-6) for v in v_coords)

    with pytest.raises(SystemExit) as exc_info:
        cli.main([str(out_obj), str(cfg_path), '--metadata'])
    assert exc_info.value.code == 1
