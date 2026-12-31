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

"""Tests for shared 2D field primitives and raster image generation."""

import pytest
from soccer_field_map_generator.generator import (
    FieldFeatureStyles,
    generate_map_image,
    MapTypes,
    MarkTypes,
)
from soccer_field_map_generator.primitives import (
    build_map_primitives,
    Circle,
    FilledCircle,
    LineSegment,
    Rectangle,
)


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
        'goal_width': 180,
        'goal_area_length': 100,
        'goal_area_width': 300,
        'penalty_mark_distance': 150,
        'center_circle_diameter': 150,
        'border_strip_width': 100,
        'penalty_area_length': 200,
        'penalty_area_width': 400,
        'field_feature_size': 30,
        'mark_type': 'cross',
        'field_feature_style': 'exact',
        'distance_map': False,
        'distance_decay': 0.0,
        'invert': True,
    }
    params.update(overrides)
    return params


def test_build_line_primitives_contains_expected_shapes():
    """Verify MapTypes.LINE produces outline, halfway line, circle, marks, and areas."""
    prims = build_map_primitives(_sample_parameters(), include_goal_back=False)
    rects = [p for p in prims if isinstance(p, Rectangle)]
    lines = [p for p in prims if isinstance(p, LineSegment)]
    circles = [p for p in prims if isinstance(p, Circle)]

    # 1 outline + 2 goal areas + 2 penalty areas (no goal_back)
    assert len(rects) == 5
    # 1 halfway line + 3 cross marks * 2 segments each
    assert len(lines) == 7
    assert len(circles) == 1
    assert circles[0].radius == pytest.approx(75.0)

    # Goal and penalty area rectangles skip the shared goal-line edge
    skipped = [r.skip_edge for r in rects if r.skip_edge is not None]
    assert sorted(skipped) == ['left', 'left', 'right', 'right']


def test_build_line_primitives_point_marks_and_goal_back():
    """Verify point marks emit FilledCircle primitives and goal_back adds two boxes."""
    prims = build_map_primitives(
        _sample_parameters(mark_type='point', goal_back=True),
        include_goal_back=True,
    )
    filled = [p for p in prims if isinstance(p, FilledCircle)]
    rects = [p for p in prims if isinstance(p, Rectangle)]
    assert len(filled) == 3
    assert len(rects) == 7


@pytest.mark.parametrize('map_type', list(MapTypes))
@pytest.mark.parametrize('feature_style', list(FieldFeatureStyles))
def test_generate_map_image_renders_all_map_types(map_type, feature_style):
    """Verify generate_map_image renders non-empty images for every MapTypes combination."""
    params = _sample_parameters(
        map_type=map_type.value,
        field_feature_style=feature_style.value,
        mark_type=MarkTypes.CROSS.value,
        invert=False,
    )
    img = generate_map_image(params)
    if map_type == MapTypes.FIELD_BOUNDARY:
        assert img.shape == (1000, 1300)
    else:
        assert img.shape == (800, 1100, 3)
    assert (img > 0).any()


@pytest.mark.parametrize(
    'overrides',
    [
        {'field_length': 0},
        {'field_width': -100},
        {'stroke_width': 0},
        {'goal_area_length': -10},
        {'mark_type': 'invalid'},
    ],
)
def test_build_map_primitives_rejects_invalid_parameters(overrides):
    """Verify invalid field parameters fail loudly with ValueError."""
    with pytest.raises(ValueError):
        build_map_primitives(_sample_parameters(**overrides))


@pytest.mark.parametrize(
    'key',
    sorted(set(_sample_parameters()) - {'distance_map', 'distance_decay', 'invert'}),
)
def test_build_map_primitives_names_missing_parameter(key):
    """Verify a missing parameter is reported instead of silently dropping markings."""
    params = _sample_parameters()
    del params[key]
    with pytest.raises(ValueError, match=f"'{key}'"):
        build_map_primitives(params)
