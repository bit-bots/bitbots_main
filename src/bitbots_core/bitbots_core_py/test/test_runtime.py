"""Python runtime API (in-process, no router needed)."""

import os
import threading
import time
from dataclasses import dataclass, field

os.environ["BB_ZENOH_CONNECT"] = ""  # in-process only
os.environ.setdefault("BB_DOMAIN_ID", str(500 + os.getpid() % 1000))

import pytest  # noqa: E402

from bitbots_core import GoalStatus, LookupError, Node, Qos, Time, param  # noqa: E402
from bitbots_core.msgs.bitbots_localization import ResetFilter  # noqa: E402
from bitbots_core.msgs.bitbots_msgs import Kick  # noqa: E402
from bitbots_core.msgs.geometry_msgs import PoseStamped, TransformStamped, Vector3  # noqa: E402
from bitbots_core.msgs.std_msgs import String  # noqa: E402


@pytest.fixture(scope="module")
def nodes():
    a = Node("py_a", args=[], mode="single")
    b = Node("py_b", args=["-p", "scoring.factor:=0.25"], mode="single")
    time.sleep(0.2)
    return a, b


def spin_until(node, predicate, timeout=3.0):
    start = time.monotonic()
    while not predicate() and time.monotonic() - start < timeout:
        node.spin_once(0.05)
    assert predicate()


def test_pubsub_and_timer(nodes):
    a, b = nodes
    received = []
    b.subscribe("/chatter", String, received.append, Qos(depth=10))
    pub = a.publisher("/chatter", String)
    time.sleep(0.2)
    ticks = []
    timer = b.timer(0.05, lambda: ticks.append(b.now()))
    pub.publish(String(data="hello"))
    spin_until(b, lambda: received and len(ticks) >= 2)
    b.destroy(timer)
    assert received[0].data == "hello"
    assert ticks[1] > ticks[0]


def test_services(nodes):
    a, b = nodes
    b.service(
        "/reset", ResetFilter, lambda req: ResetFilter.Response(success=req.init_mode == ResetFilter.Request.POSE)
    )
    client = a.client("/reset", ResetFilter)
    assert client.wait_for_service(2.0)
    future = client.call_async(ResetFilter.Request(init_mode=4))
    spin_until(b, lambda: future.done() or (a.spin_once(0.01) and False))
    while not future.done():
        a.spin_once(0.05)
    assert future.result().success
    # Synchronous call while another thread spins the server
    stop = threading.Event()
    t = threading.Thread(target=lambda: [b.spin_once(0.05) for _ in iter(lambda: stop.is_set(), True)])
    t.start()
    try:
        assert not client.call(ResetFilter.Request(init_mode=1), timeout=2.0).success
    finally:
        stop.set()
        t.join()


def test_actions(nodes):
    a, b = nodes

    def execute(goal):
        for i in range(3):
            goal.publish_feedback(Kick.Feedback(time_remaining=float(3 - i)))
        goal.succeed(Kick.Result(result=Kick.Result.SUCCESS))

    b.action_server("/kick", Kick, execute)
    client = a.action_client("/kick", Kick)
    assert client.wait_for_server(2.0)
    feedback = []
    goal = client.send_goal(Kick.Goal(strength=2.0), feedback_callback=lambda f: feedback.append(f.time_remaining))
    assert goal.accepted
    status, result = goal.result(timeout=2.0)
    spin_until(a, lambda: len(feedback) == 3)
    assert status == GoalStatus.SUCCEEDED and result.result == Kick.Result.SUCCESS
    assert feedback == [3.0, 2.0, 1.0]
    # Non-blocking result (rclpy's get_result_async)
    sent = client.send_goal_async(Kick.Goal(strength=1.0))
    spin_until(a, sent.done)
    result_future = sent.result().get_result_async()
    done = []
    result_future.add_done_callback(lambda f: done.append(f.result()))
    spin_until(a, lambda: bool(done))
    assert done[0].status == GoalStatus.SUCCEEDED and done[0].result.result == Kick.Result.SUCCESS


@dataclass
class Scoring:
    factor: float = param(0.5, "Weight of the line measurements", min=0.0, max=1.0)


@dataclass
class Config:
    rate: float = param(25.0, "Rate", min=1.0, read_only=True)
    frame: str = param("map", "Map frame")
    ids: list[int] = param([1, 2], "Ids")
    scoring: Scoring = field(default_factory=Scoring)


def test_params(nodes):
    a, b = nodes
    cfg = b.params(Config)
    assert cfg.value.scoring.factor == 0.25 and cfg.value.ids == [1, 2]
    changes = []
    cfg.on_change(changes.append)
    remote = a.remote_params(b.fqn)
    assert remote.get("scoring.factor") == 0.25
    remote.set("scoring.factor", 0.75)
    with pytest.raises(ValueError):
        remote.set("scoring.factor", 3.0)
    with pytest.raises(ValueError):
        cfg.set("rate", 10.0)
    spin_until(b, lambda: changes)
    assert cfg.value.scoring.factor == 0.75
    descriptors = {d["path"]: d for d in remote.descriptors()}
    assert descriptors["scoring.factor"]["max"] == 1.0


def test_tf(nodes):
    a, b = nodes
    stamp = a.now()
    t = TransformStamped(child_frame_id="base_footprint")
    t.header.frame_id = "odom"
    t.header.stamp = stamp.to_msg()
    t.transform.translation = Vector3(x=1.0)
    t.transform.rotation.w = 1.0
    a.static_tf_broadcaster.send_transform(t)
    tf = b.tf
    result = tf.lookup_transform("odom", "base_footprint", timeout=2.0)
    assert result.transform.translation.x == pytest.approx(1.0)
    pose = PoseStamped()
    pose.header.frame_id = "base_footprint"
    pose.pose.orientation.w = 1.0
    out = tf.transform(pose, "odom")
    assert out.header.frame_id == "odom" and out.pose.position.x == pytest.approx(1.0)
    with pytest.raises(LookupError):
        tf.lookup_transform("odom", "nowhere")
    assert isinstance(b.now(), Time)


def test_undeclared_params_from_files(tmp_path):
    from bitbots_core import Node

    params = tmp_path / "params.yaml"
    params.write_text("free:\n  ros__parameters:\n    a: 1\n    group:\n      b: [1, 2]\n")
    node = Node("free", ["--params-file", str(params)], allow_undeclared_params=True)
    assert node.get_param("a") == 1
    assert node.get_param("group") == {"b": [1, 2]}
    assert node.get_param("") == {"a": 1, "group": {"b": [1, 2]}}
    strict = Node("free", ["--params-file", str(params)])
    assert strict.get_param("a") is None
    node.shutdown()
    strict.shutdown()
