import mujoco
import pytest
from bitbots_mujoco_sim.camera import Camera


def test_camera_without_renderer_skips_gl_and_keeps_intrinsics():
    xml = """
    <mujoco>
      <worldbody>
        <camera name="test_cam" pos="0 0 1"/>
      </worldbody>
    </mujoco>
    """
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)

    cam = Camera(model, data, name="test_cam", create_renderer=False)
    assert cam.renderer is None
    assert cam.width > 0
    assert cam.height > 0
    assert cam.fx > 0
    assert cam.fy > 0
    with pytest.raises(RuntimeError, match="disabled"):
        cam.render()
