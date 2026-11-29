"""Behavior of the Rust-backed Python message classes."""

import copy
import importlib
import os
import pickle
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

from bitbots_core.msgs import foxglove, geometry_msgs, get_type, sensor_msgs, std_msgs
from bitbots_core.msgs.bitbots_localization import ResetFilter
from bitbots_core.msgs.bitbots_msgs import Kick, RobotControlState

PROTO_DIR = Path(__file__).resolve().parents[3] / "bitbots_msgs" / "proto"


def test_keyword_constructor_and_defaults():
    p = geometry_msgs.Pose(position=geometry_msgs.Point(x=1.0, y=2), orientation=geometry_msgs.Quaternion(w=1.0))
    assert p.position.x == 1.0 and p.position.y == 2.0 and p.orientation.w == 1.0
    assert Kick.Goal().timeout == -1.0  # default from the interface definition
    assert len(geometry_msgs.PoseWithCovariance().covariance) == 36  # fixed size array
    with pytest.raises(TypeError):
        geometry_msgs.Point(q=1.0)


def test_nested_write_through():
    msg = geometry_msgs.PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp.sec = 3
    msg.pose.pose.position.x = 1.5
    msg.pose.covariance[0] = 0.25
    assert msg.header.frame_id == "map"
    assert msg.header.stamp.sec == 3
    assert msg.pose.pose.position.x == 1.5
    assert msg.pose.covariance[0] == 0.25
    # Views keep working after being stored in a variable
    pos = msg.pose.pose.position
    pos.y = -2.0
    assert msg.pose.pose.position.y == -2.0
    assert msg._stamp_ns() == 3_000_000_000


def test_assignment_copies_value():
    point = geometry_msgs.Point(x=1.0)
    pose = geometry_msgs.Pose(position=point)
    point.x = 5.0  # pose holds its own copy
    assert pose.position.x == 1.0


def test_replace_and_copy():
    a = geometry_msgs.Point(x=1.0, y=2.0)
    b = a.replace(y=3.0)
    assert (a.y, b.y, b.x) == (2.0, 3.0, 1.0)
    c = copy.deepcopy(a)
    c.x = 9.0
    assert a.x == 1.0 and a == geometry_msgs.Point(x=1.0, y=2.0) and a != c


def test_repeated_fields():
    js = sensor_msgs.JointState(name=["a", "b"], position=[0.5, -1.0])
    js.name.append("c")
    js.position.extend([2.0])
    js.velocity = [1.0, 2.0, 3.0]
    js.velocity[:] = [0.0]
    assert list(js.name) == ["a", "b", "c"]
    assert js.position == [0.5, -1.0, 2.0]
    assert js.velocity.to_list() == [0.0]
    assert js.name[-1] == "c" and js.name[0:2] == ["a", "b"]
    del js.name[0]
    assert len(js.name) == 2

    path = foxglove.PosesInFrame(frame_id="map")
    path.poses.append(foxglove.Pose())
    path.poses[0].position.x = 4.0  # element views write through
    assert path.poses[0].position.x == 4.0
    popped = path.poses.pop()
    assert popped.position.x == 4.0 and len(path.poses) == 0


def test_constants_nested_types_and_registry():
    assert RobotControlState.FALLEN == 2
    assert ResetFilter.Request.POSE == 4
    assert ResetFilter.KIND == "service"
    assert foxglove.LinePrimitive.Type.LINE_LOOP == 1
    assert get_type("bitbots_localization.ResetFilter.Request") is ResetFilter.Request
    assert get_type("std_msgs.Header") is std_msgs.Header


def test_serialization_and_pickle():
    msg = foxglove.RawImage(width=2, height=1, encoding="rgb8", step=6, data=bytes(range(6)), frame_id="cam")
    again = foxglove.RawImage.deserialize(msg.serialize())
    assert again == msg and again.data == bytes(range(6))
    assert pickle.loads(pickle.dumps(msg)) == msg
    fx = foxglove.JointState(name="j", position=0.0)  # proto3 optional
    assert fx.position == 0.0 and fx.velocity is None
    assert "Point(x=1.0" in repr(geometry_msgs.Point(x=1.0))


def test_wire_compatible_with_reference_protobuf():
    tmp = Path(tempfile.mkdtemp())
    include = Path(os.environ.get("CONDA_PREFIX", sys.prefix)) / "include"
    protos = [str(p.relative_to(PROTO_DIR)) for p in PROTO_DIR.rglob("*.proto")]
    subprocess.run(["protoc", f"-I{PROTO_DIR}", f"-I{include}", f"--python_out={tmp}", *protos], check=True)
    # Avoid clashes with installed ROS packages of the same name
    (tmp / "geometry_msgs" / "__init__.py").touch()
    (tmp / "std_msgs" / "__init__.py").touch()
    (tmp / "builtin_interfaces" / "__init__.py").touch()
    for k in [k for k in sys.modules if k.split(".")[0] in ("geometry_msgs", "std_msgs", "builtin_interfaces")]:
        del sys.modules[k]
    sys.path.insert(0, str(tmp))
    try:
        ref_mod = importlib.import_module("geometry_msgs.PoseWithCovarianceStamped_pb2")
        msg = geometry_msgs.PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp.sec = -5
        msg.pose.pose.position.x = 1.25
        msg.pose.covariance = [float(i) for i in range(36)]
        ref = ref_mod.PoseWithCovarianceStamped.FromString(msg.serialize())
        assert ref.header.frame_id == "map" and ref.header.stamp.sec == -5
        assert list(ref.pose.covariance) == list(msg.pose.covariance)
        assert geometry_msgs.PoseWithCovarianceStamped.deserialize(ref.SerializeToString()) == msg
    finally:
        sys.path.remove(str(tmp))


def test_cached_views_keep_path_semantics():
    msg = geometry_msgs.PoseStamped()
    assert msg.pose is msg.pose  # cached view
    pos = msg.pose.position
    msg.pose = geometry_msgs.Pose(position=geometry_msgs.Point(x=3.0))
    assert pos.x == 3.0  # views follow the field path, also after reassignment
    pos.x = 4.0
    assert msg.pose.position.x == 4.0
    copy = msg.copy()
    copy.pose.position.x = 5.0
    assert msg.pose.position.x == 4.0  # copies have their own storage and caches


def test_cached_list_element_views():
    path = foxglove.PosesInFrame()
    path.poses.extend([foxglove.Pose(), foxglove.Pose()])
    second = path.poses[1]
    second.position.x = 2.0
    del path.poses[0]
    # Element views are index based (like before caching): index 1 no longer exists
    with pytest.raises(IndexError):
        _ = second.position.x
    assert path.poses[0].position.x == 2.0
    path.poses.append(foxglove.Pose(position=foxglove.Vector3(x=7.0)))
    assert second.position.x == 7.0  # index 1 exists again


def test_no_memory_growth_with_cached_views():
    import gc
    import resource

    def churn():
        for _ in range(50_000):
            m = geometry_msgs.PoseStamped()
            m.pose.position.x = 1.0
            m.header.frame_id = "map"
            _ = list(foxglove.PosesInFrame(poses=[foxglove.Pose()]).poses)

    churn()
    gc.collect()
    before = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    for _ in range(3):
        churn()
    gc.collect()
    after = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    assert after - before < 10_000, f"max RSS grew by {after - before} KiB"


def test_repeated_field_list_api():
    js = sensor_msgs.JointState(name=["a", "b", "a"], position=[1.0, 2.0])
    assert js.name.index("b") == 1 and js.name.index("a", 1) == 2
    assert js.name.count("a") == 2 and "b" in js.name and "c" not in js.name
    assert list(reversed(js.position)) == [2.0, 1.0]
    assert js.position + [3.0] == [1.0, 2.0, 3.0] and [0.0] + js.position == [0.0, 1.0, 2.0]
    with pytest.raises(ValueError):
        js.name.index("c")


def test_numpify_msgify_roundtrip():
    import numpy as np

    from bitbots_core.geometry import msgify, numpify
    from bitbots_core.msgs.geometry_msgs import Point, Quaternion

    p = msgify(Point, np.array([1.0, 2.0, 3.0]))
    assert (p.x, p.y, p.z) == (1.0, 2.0, 3.0)
    q = msgify(Quaternion, [0.0, 0.0, 0.6, 0.8])
    assert (q.z, q.w) == (0.6, 0.8)
    assert list(numpify(q)) == [0.0, 0.0, 0.6, 0.8]


def test_numpify_transform_and_pose():
    import math

    import numpy as np

    from bitbots_core.geometry import numpify
    from bitbots_core.msgs.geometry_msgs import Point, Pose, Quaternion, Transform, Vector3

    yaw = 0.5
    q = Quaternion(z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    t = numpify(Transform(translation=Vector3(x=1.0, y=2.0, z=3.0), rotation=q))
    assert t.shape == (4, 4) and np.allclose(t[:3, 3], [1, 2, 3]) and np.allclose(t[3], [0, 0, 0, 1])
    assert np.isclose(math.atan2(t[1, 0], t[0, 0]), yaw)
    assert np.allclose(numpify(Pose(position=Point(x=1.0, y=2.0, z=3.0), orientation=q)), t)


def test_pointcloud_roundtrip():
    import numpy as np

    from bitbots_core import Time
    from bitbots_core.pointcloud import from_points, to_array

    points = np.array([[1.0, 2.0, 3.0], [-4.5, 0.25, 0.0]])
    cloud = from_points("base_footprint", Time.from_seconds(2.0), points)
    assert (cloud.point_stride, [f.name for f in cloud.fields], cloud.frame_id) == (
        12,
        ["x", "y", "z"],
        "base_footprint",
    )
    assert np.allclose(to_array(cloud), points)
    rgb = np.zeros(2, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
    rgb["x"], rgb["rgb"] = [1.0, 2.0], [0xFF0000, 0x00FF00]
    cloud = from_points("map", Time(), rgb)
    assert cloud.point_stride == 16
    assert np.allclose(to_array(cloud, ("x", "rgb")), [[1.0, 0xFF0000], [2.0, 0x00FF00]])
