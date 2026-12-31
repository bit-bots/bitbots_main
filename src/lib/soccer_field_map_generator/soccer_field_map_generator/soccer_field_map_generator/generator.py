# Copyright (c) 2023 Hamburg Bit-Bots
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

"""Raster map image generation and configuration helpers for soccer fields."""

import math
from typing import Optional, Tuple

import cv2
import numpy as np
from scipy import ndimage
from soccer_field_map_generator.primitives import (
    build_map_primitives,
    Circle,
    FieldFeatureStyles,
    FilledCircle,
    LineSegment,
    MapTypes,
    MarkTypes,
    Rectangle,
)
import yaml

__all__ = [
    'FieldFeatureStyles',
    'MapTypes',
    'MarkTypes',
    'drawCross',
    'drawDistance',
    'generate_map_image',
    'generate_metadata',
    'load_config_file',
]


def drawCross(img, point, color, width=5, length=15):
    vertical_start = (point[0], point[1] - length)
    vertical_end = (point[0], point[1] + length)
    horizontal_start = (point[0] - length, point[1])
    horizontal_end = (point[0] + length, point[1])
    img = cv2.line(img, vertical_start, vertical_end, color, width)
    img = cv2.line(img, horizontal_start, horizontal_end, color, width)


def drawDistance(image, decay_factor):
    # Calc distances
    distance_map = ndimage.distance_transform_edt(255 - image)

    # Activation function that leads to a faster decay at the beginning
    # and a slower decay at the end and is parameterized by the decay factor
    if not math.isclose(decay_factor, 0):
        distance_map = np.exp(-distance_map * decay_factor * 0.1)
    else:
        distance_map = -distance_map

    # Scale to bounds of uint8 (0-255)
    return cv2.normalize(
        distance_map,
        None,
        alpha=0,
        beta=255,
        norm_type=cv2.NORM_MINMAX,
        dtype=cv2.CV_64F,
    ).astype(np.uint8)


def _to_pixel(
    x_cm: float,
    y_cm: float,
    origin_x: float,
    origin_y: float,
) -> Tuple[int, int]:
    """Convert field-centered centimeters to OpenCV (col, row) integer pixel coordinates."""
    return (int(math.floor(origin_x + x_cm)), int(math.floor(origin_y + y_cm)))


def generate_map_image(parameters):
    target = MapTypes(parameters['map_type'])
    field_length = parameters['field_length']
    field_width = parameters['field_width']
    border_strip_width = parameters['border_strip_width']
    distance_map = parameters['distance_map']
    distance_decay = parameters['distance_decay']
    invert = parameters['invert']

    # Color of the lines and marks
    color = (255, 255, 255)  # white

    # Size of complete turf field (field with outside borders)
    image_size = (
        field_width + border_strip_width * 2,
        field_length + border_strip_width * 2,
        3,
    )

    if target == MapTypes.FIELD_BOUNDARY:
        # Larger 2D canvas because the boundary is drawn around the outer border strip
        img = np.zeros((image_size[0] + 200, image_size[1] + 200), np.uint8)
        origin_x = field_length / 2.0 + border_strip_width + 100.0
        origin_y = field_width / 2.0 + border_strip_width + 100.0
    else:
        img = np.zeros(image_size, np.uint8)
        origin_x = field_length / 2.0 + border_strip_width
        origin_y = field_width / 2.0 + border_strip_width

    primitives = build_map_primitives(parameters)
    for prim in primitives:
        if isinstance(prim, LineSegment):
            pt0 = _to_pixel(prim.x0, prim.y0, origin_x, origin_y)
            pt1 = _to_pixel(prim.x1, prim.y1, origin_x, origin_y)
            img = cv2.line(img, pt0, pt1, color, int(round(prim.stroke_width)))
        elif isinstance(prim, Rectangle):
            pt0 = _to_pixel(prim.x0, prim.y0, origin_x, origin_y)
            pt1 = _to_pixel(prim.x1, prim.y1, origin_x, origin_y)
            img = cv2.rectangle(img, pt0, pt1, color, int(round(prim.stroke_width)))
        elif isinstance(prim, Circle):
            center = _to_pixel(prim.cx, prim.cy, origin_x, origin_y)
            img = cv2.circle(
                img, center, int(math.floor(prim.radius)), color, int(round(prim.stroke_width))
            )
        elif isinstance(prim, FilledCircle):
            center = _to_pixel(prim.cx, prim.cy, origin_x, origin_y)
            img = cv2.circle(img, center, int(math.floor(prim.radius)), color, -1)
        else:
            raise TypeError(f'Unsupported primitive: {prim!r}')

    # Create distance map
    if distance_map:
        img = drawDistance(img, distance_decay)

    # Invert
    if invert:
        img = 255 - img

    return img


def generate_metadata(parameters: dict, image_name: str) -> dict:
    # Get the field dimensions in cm
    field_dimensions = np.array(
        [parameters['field_length'], parameters['field_width'], 0]
    )
    # Add the border strip
    field_dimensions[:2] += 2 * parameters['border_strip_width']
    # Get the origin
    origin = -field_dimensions / 2
    # Convert to meters
    origin /= 100

    # Generate the metadata
    return {
        'image': image_name,
        'resolution': 0.01,
        'origin': origin.tolist(),
        'occupied_thresh': 0.99,
        'free_thresh': 0.196,
        'negate': int(parameters['invert']),
    }


def load_config_file(file) -> Optional[dict]:
    # Load the parameters from the file
    config_file = yaml.load(file, Loader=yaml.FullLoader)
    # Check if the file is valid (has the correct fields)
    if (
        'header' in config_file
        and 'type' in config_file['header']
        and 'version' in config_file['header']
        and 'parameters' in config_file
        and config_file['header']['version'] == '1.0'
        and config_file['header']['type'] == 'map_generator_config'
    ):
        return config_file['parameters']
