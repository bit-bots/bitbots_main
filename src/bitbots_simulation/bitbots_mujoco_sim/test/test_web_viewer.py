from types import SimpleNamespace

import mujoco
import numpy as np
import pytest
import viser
from ament_index_python.packages import get_package_share_directory
from bitbots_mujoco_sim.simulation import Simulation
from bitbots_mujoco_sim.world import generate_world_xml
from mjviser import Viewer


def test_untextured_pitch_is_shown_in_material_color_below_field_lines():
    pkg_share = get_package_share_directory("bitbots_mujoco_sim")
    model = mujoco.MjModel.from_xml_path(str(generate_world_xml((1, 0), pkg_share, "piplus", field_name="hsl_kid")))
    server = viser.ViserServer(host="127.0.0.1", port=0, verbose=False)
    try:
        scene = Viewer(model, mujoco.MjData(model), server=server).scene.server.scene
        # Guards against mjviser renaming its grid nodes, which would leave the grid covering the pitch.
        assert "/fixed_bodies/world/pitch" in scene._handle_from_node_name

        added = {}

        def add_image(name, image, width, height, *, position, **_kwargs):
            added[name] = (image, width, height, position)

        fake_scene = SimpleNamespace(add_image=add_image, remove_by_name=scene.remove_by_name)
        Simulation._add_field_textures(SimpleNamespace(model=model), SimpleNamespace(scene=fake_scene))
        assert "/fixed_bodies/world/pitch" not in scene._handle_from_node_name
    finally:
        server.stop()

    image, width, height, position = added["/fixed_bodies/field_textures/pitch"]
    pitch = model.geom("pitch")
    material_color = model.mat_rgba[int(pitch.matid[0]), :3]
    assert image.reshape(-1, 3) / 255.0 == pytest.approx(np.tile(material_color, (4, 1)), abs=1 / 255)
    assert (width, height) == pytest.approx(tuple(2 * pitch.size[:2]))
    assert position[2] < pitch.pos[2]
