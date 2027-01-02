import mujoco
import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.segmentation_vision import (
    LABEL_BACKGROUND,
    LABEL_BALL,
    LABEL_LINE,
    LABEL_ROBOT_BASE,
    build_geom_label_lut,
    create_segmentation_scene_option,
    extract_balls_from_labels,
    extract_line_mask_from_labels,
    extract_robots_from_labels,
    segment_to_labels,
)
from bitbots_mujoco_sim.world import generate_world_xml
from builtin_interfaces.msg import Time as TimeMsg
from soccer_vision_attribute_msgs.msg import Robot as RobotAttribute


def test_build_geom_label_lut_maps_ball_lines_and_robots():
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((1, 1), pkg_share, "piplus", field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))

    lut, robot_labels = build_geom_label_lut(model)
    assert set(robot_labels.keys()) == {0, 1}
    assert robot_labels[0] == LABEL_ROBOT_BASE
    assert robot_labels[1] == LABEL_ROBOT_BASE + 1

    ball_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ball")
    line_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "field_lines")
    pitch_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pitch")
    assert lut[ball_gid] == LABEL_BALL
    assert lut[line_gid] == LABEL_LINE
    assert lut[pitch_gid] == LABEL_BACKGROUND
    assert int(np.count_nonzero(lut == LABEL_ROBOT_BASE)) > 10
    assert int(np.count_nonzero(lut == LABEL_ROBOT_BASE + 1)) > 10


def test_segmentation_scene_hides_only_the_goal_nets():
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    world_path = generate_world_xml((1, 1), pkg_share, "piplus", field_name="hsl_kid")
    model = mujoco.MjModel.from_xml_path(str(world_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    def visible_geoms(option: mujoco.MjvOption) -> set[int]:
        scene = mujoco.MjvScene(model, maxgeom=10000)
        mujoco.mjv_updateScene(model, data, option, None, mujoco.MjvCamera(), int(mujoco.mjtCatBit.mjCAT_ALL), scene)
        geom_type = int(mujoco.mjtObj.mjOBJ_GEOM)
        return {geom.objid for geom in scene.geoms[: scene.ngeom] if geom.objtype == geom_type}

    hidden = visible_geoms(mujoco.MjvOption()) - visible_geoms(create_segmentation_scene_option())
    nets = {
        geom_id
        for geom_id in range(model.ngeom)
        if model.geom_rgba[geom_id, 3] < 1.0 and model.body(model.geom_bodyid[geom_id]).name.startswith("goal_frame")
    }
    # Back, top and both sides of the two goals
    assert len(nets) == 8
    assert hidden == nets


def test_segment_to_labels_and_extraction_scales_bboxes_and_excludes_self():
    # Synthetic half-res (188x336) segmentation image representing a 376x672 camera
    h_r, w_r = 188, 336
    h_out, w_out = 376, 672
    geom_type = int(mujoco.mjtObj.mjOBJ_GEOM)
    geom_to_label = np.array(
        [LABEL_BACKGROUND, LABEL_BALL, LABEL_LINE, LABEL_ROBOT_BASE, LABEL_ROBOT_BASE + 1], dtype=np.int16
    )
    robot_labels = {0: LABEL_ROBOT_BASE, 1: LABEL_ROBOT_BASE + 1}

    seg = np.full((h_r, w_r, 2), -1, dtype=np.int32)
    # Ball occupies x in [50..59], y in [80..89] at half res -> [100..120], [160..180] at full res
    seg[80:90, 50:60, 0] = 1
    seg[80:90, 50:60, 1] = geom_type
    # Line stripe at y in [100..104]
    seg[100:105, 10:200, 0] = 2
    seg[100:105, 10:200, 1] = geom_type
    # Observer's own foot (robot 0, geom 3) at bottom of image — must be excluded
    seg[170:188, 120:160, 0] = 3
    seg[170:188, 120:160, 1] = geom_type
    # Other robot (robot 1, geom 4) at x in [200..219], y in [40..99] -> [400..440], [80..200]
    seg[40:100, 200:220, 0] = 4
    seg[40:100, 200:220, 1] = geom_type

    labels = segment_to_labels(seg, geom_to_label)
    stamp = TimeMsg(sec=3, nanosec=42)
    frame_id = "zed_left_camera_optical_frame"

    balls_msg = extract_balls_from_labels(
        labels, stamp=stamp, frame_id=frame_id, output_width=w_out, output_height=h_out, min_pixels=2
    )
    assert balls_msg.header.frame_id == frame_id
    assert len(balls_msg.balls) == 1
    b = balls_msg.balls[0]
    assert (b.center.x, b.center.y) == pytest.approx((110.0, 170.0))
    assert (b.bb.center.position.x, b.bb.center.position.y) == pytest.approx((110.0, 170.0))
    assert (b.bb.size_x, b.bb.size_y) == pytest.approx((20.0, 20.0))

    robots_msg = extract_robots_from_labels(
        labels,
        observer_robot_index=0,
        robot_index_to_label=robot_labels,
        stamp=stamp,
        frame_id=frame_id,
        output_width=w_out,
        output_height=h_out,
        min_pixels=4,
    )
    assert len(robots_msg.robots) == 1
    r = robots_msg.robots[0]
    assert (r.bb.center.position.x, r.bb.center.position.y) == pytest.approx((420.0, 140.0))
    assert (r.bb.size_x, r.bb.size_y) == pytest.approx((40.0, 120.0))
    assert r.attributes.team == int(RobotAttribute.TEAM_UNKNOWN)
    assert r.attributes.player_number == int(RobotAttribute.NUMBER_UNKNOWN)

    line_msg = extract_line_mask_from_labels(
        labels, stamp=stamp, frame_id=frame_id, output_width=w_out, output_height=h_out
    )
    assert line_msg.encoding == "8UC1"
    assert (line_msg.width, line_msg.height, line_msg.step) == (w_out, h_out, w_out)
    mask = np.frombuffer(line_msg.data, dtype=np.uint8).reshape((h_out, w_out))
    assert np.all(mask[200:210, 20:400] == 255)
    assert np.count_nonzero(mask[:190, :]) == 0


def test_extract_balls_returns_empty_when_below_min_pixels():
    labels = np.zeros((94, 168), dtype=np.int16)
    labels[10, 10] = LABEL_BALL
    msg = extract_balls_from_labels(
        labels, stamp=TimeMsg(), frame_id="cam", output_width=672, output_height=376, min_pixels=2
    )
    assert msg.balls == []
