from pathlib import Path

import cv2
import numpy as np
import pytest
from bitbots_parameter_blackboard.field_publisher import field_map_msg, load_field_map

FIELD_MAPS = sorted((Path(__file__).parents[1] / "config" / "fields").glob("*/lines.png"))


def test_field_map_msg_is_centered_and_inverted():
    field_map = np.array([[0, 100, 50], [100, 0, 25]], dtype=np.uint8)
    msg = field_map_msg(field_map, "map")
    assert msg.header.frame_id == "map"
    assert (msg.info.width, msg.info.height) == (3, 2)
    assert msg.info.origin.position.x == pytest.approx(-msg.info.width / 2 * msg.info.resolution)
    assert msg.info.origin.position.y == pytest.approx(-msg.info.height / 2 * msg.info.resolution)
    assert list(msg.data) == [100, 0, 50, 0, 100, 75]


@pytest.mark.parametrize("path", FIELD_MAPS, ids=lambda path: path.parent.name)
def test_shipped_field_maps_are_valid(path):
    assert load_field_map(path).size > 0


def test_missing_field_map_is_rejected(tmp_path):
    with pytest.raises(ValueError, match="Could not load"):
        load_field_map(tmp_path / "lines.png")


def test_field_map_beyond_expected_range_is_rejected(tmp_path):
    path = tmp_path / "lines.png"
    cv2.imwrite(str(path), np.array([[0, 255]], dtype=np.uint8))
    with pytest.raises(ValueError, match="255"):
        load_field_map(path)
