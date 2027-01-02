"""End-to-end ROS 2 integration tests for bitbots_zenoh_domain_bridge.

Verifies across separate ROS_DOMAIN_IDs with a real rmw_zenohd router:
1. VOLATILE topic bridging + prefix stripping + liveliness graph discovery
2. TRANSIENT_LOCAL topic bridging to a late-joining subscriber
3. Service bridging (AddTwoInts) including wait_for_service()
4. Action bridging (Fibonacci) including send_goal, feedback, status, and get_result
"""

from __future__ import annotations

import subprocess
import time
from pathlib import Path

import pytest
import yaml
from example_interfaces.action import Fibonacci
from example_interfaces.srv import AddTwoInts
from rclpy.action import ActionClient, ActionServer
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def _find_bridge_binary() -> str:
    # Prefer ROS 2 installed executable, fall back to PATH lookup via ros2 pkg prefix.
    res = subprocess.run(
        ["ros2", "pkg", "prefix", "bitbots_zenoh_domain_bridge"],
        capture_output=True,
        text=True,
        check=True,
    )
    prefix = Path(res.stdout.strip())
    binary = prefix / "lib" / "bitbots_zenoh_domain_bridge" / "zenoh_domain_bridge"
    assert binary.is_file(), f"zenoh_domain_bridge binary not found at {binary}"
    return str(binary)


@pytest.fixture
def bridge_env(tmp_path: Path):
    cfg_path = tmp_path / "bridge.yaml"
    cfg = {
        "node_name": "test_zenoh_bridge",
        "service_timeout_ms": 15000,
        "rules": [
            # Domain 41 -> Domain 42: exact fan-out + prefix strip
            {"from_domain": 41, "to_domains": [42], "from_topic": "/shared_chatter", "to_topic": "/shared_chatter"},
            {"from_domain": 41, "to_domains": [42], "from_topic": "/latched_msg", "to_topic": "/latched_msg"},
            {"from_domain": 41, "to_domains": [42], "from_topic": "/robot42/*", "to_topic": "/*"},
            # Domain 42 -> Domain 41: reverse prefix add (service + action server on 42)
            {"from_domain": 42, "to_domains": [41], "from_topic": "/add_two_ints", "to_topic": "/robot42/add_two_ints"},
            {"from_domain": 42, "to_domains": [41], "from_topic": "/fibonacci/*", "to_topic": "/robot42/fibonacci/*"},
        ],
    }
    cfg_path.write_text(yaml.safe_dump(cfg))

    zenohd = subprocess.Popen(
        ["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(0.8)
    bridge = subprocess.Popen(
        [_find_bridge_binary(), str(cfg_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    time.sleep(0.8)
    assert bridge.poll() is None, f"Bridge exited early: {bridge.stdout.read() if bridge.stdout else ''}"

    try:
        yield bridge
    finally:
        bridge.terminate()
        try:
            bridge.wait(timeout=3)
        except subprocess.TimeoutExpired:
            bridge.kill()
        zenohd.terminate()
        try:
            zenohd.wait(timeout=3)
        except subprocess.TimeoutExpired:
            zenohd.kill()


def _spin_both(ex_a: SingleThreadedExecutor, ex_b: SingleThreadedExecutor, duration_s: float) -> None:
    deadline = time.monotonic() + duration_s
    while time.monotonic() < deadline:
        ex_a.spin_once(timeout_sec=0.01)
        ex_b.spin_once(timeout_sec=0.01)


def test_volatile_and_prefix_topic_with_liveliness(bridge_env):
    ctx41 = Context()
    ctx42 = Context()
    ctx41.init(domain_id=41)
    ctx42.init(domain_id=42)
    n41 = Node("pub_node_41", context=ctx41)
    n42 = Node("sub_node_42", context=ctx42)
    ex41 = SingleThreadedExecutor(context=ctx41)
    ex42 = SingleThreadedExecutor(context=ctx42)
    ex41.add_node(n41)
    ex42.add_node(n42)

    try:
        p_shared = n41.create_publisher(String, "/shared_chatter", 10)
        p_prefixed = n41.create_publisher(String, "/robot42/status", 10)

        got_shared: list[str] = []
        got_prefixed: list[str] = []
        n42.create_subscription(String, "/shared_chatter", lambda m: got_shared.append(m.data), 10)
        n42.create_subscription(String, "/status", lambda m: got_prefixed.append(m.data), 10)

        # Wait for liveliness discovery and deliver messages
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and (len(got_shared) < 3 or len(got_prefixed) < 3):
            p_shared.publish(String(data="hello-shared"))
            p_prefixed.publish(String(data="hello-prefixed"))
            _spin_both(ex41, ex42, 0.05)

        assert len(got_shared) >= 3 and got_shared[-1] == "hello-shared"
        assert len(got_prefixed) >= 3 and got_prefixed[-1] == "hello-prefixed"

        # Verify ROS 2 graph liveliness tokens are visible on domain 42
        topics = dict(n42.get_topic_names_and_types())
        assert "/shared_chatter" in topics
        assert "std_msgs/msg/String" in topics["/shared_chatter"]
        assert "/status" in topics
        assert "std_msgs/msg/String" in topics["/status"]
        # Verify source publisher sees subscriber count via mirrored MS token
        assert p_shared.get_subscription_count() >= 1
    finally:
        ex41.shutdown()
        ex42.shutdown()
        n41.destroy_node()
        n42.destroy_node()
        ctx41.shutdown()
        ctx42.shutdown()


def test_transient_local_latched_topic(bridge_env):
    ctx41 = Context()
    ctx42 = Context()
    ctx41.init(domain_id=41)
    ctx42.init(domain_id=42)
    n41 = Node("latched_pub_41", context=ctx41)
    n42 = Node("latched_sub_42", context=ctx42)
    ex41 = SingleThreadedExecutor(context=ctx41)
    ex42 = SingleThreadedExecutor(context=ctx42)
    ex41.add_node(n41)
    ex42.add_node(n42)

    latched_qos = QoSProfile(
        depth=1,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    try:
        pub = n41.create_publisher(String, "/latched_msg", latched_qos)
        _spin_both(ex41, ex42, 0.4)
        pub.publish(String(data="cached-before-sub"))
        _spin_both(ex41, ex42, 0.5)

        # Late-joining subscriber on domain 42 should still receive the latched sample
        got: list[str] = []
        n42.create_subscription(String, "/latched_msg", lambda m: got.append(m.data), latched_qos)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not got:
            _spin_both(ex41, ex42, 0.05)

        assert got == ["cached-before-sub"]
    finally:
        ex41.shutdown()
        ex42.shutdown()
        n41.destroy_node()
        n42.destroy_node()
        ctx41.shutdown()
        ctx42.shutdown()


def test_service_bridging(bridge_env):
    ctx41 = Context()
    ctx42 = Context()
    ctx41.init(domain_id=41)
    ctx42.init(domain_id=42)
    n41 = Node("srv_client_41", context=ctx41)
    n42 = Node("srv_server_42", context=ctx42)
    ex41 = SingleThreadedExecutor(context=ctx41)
    ex42 = SingleThreadedExecutor(context=ctx42)
    ex41.add_node(n41)
    ex42.add_node(n42)

    try:

        def handle_add(req: AddTwoInts.Request, resp: AddTwoInts.Response) -> AddTwoInts.Response:
            resp.sum = req.a + req.b
            return resp

        n42.create_service(AddTwoInts, "/add_two_ints", handle_add)
        client = n41.create_client(AddTwoInts, "/robot42/add_two_ints")

        assert client.wait_for_service(timeout_sec=5.0), "Bridged service was not discovered via liveliness"
        fut = client.call_async(AddTwoInts.Request(a=19, b=23))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not fut.done():
            _spin_both(ex41, ex42, 0.05)

        assert fut.done()
        assert fut.result().sum == 42
    finally:
        ex41.shutdown()
        ex42.shutdown()
        n41.destroy_node()
        n42.destroy_node()
        ctx41.shutdown()
        ctx42.shutdown()


def test_action_bridging(bridge_env):
    ctx41 = Context()
    ctx42 = Context()
    ctx41.init(domain_id=41)
    ctx42.init(domain_id=42)
    n41 = Node("act_client_41", context=ctx41)
    n42 = Node("act_server_42", context=ctx42)
    ex41 = SingleThreadedExecutor(context=ctx41)
    ex42 = SingleThreadedExecutor(context=ctx42)
    ex41.add_node(n41)
    ex42.add_node(n42)

    try:

        def execute_cb(goal_handle):
            seq = [0, 1]
            for i in range(1, goal_handle.request.order):
                seq.append(seq[i] + seq[i - 1])
                goal_handle.publish_feedback(Fibonacci.Feedback(sequence=list(seq)))
                time.sleep(0.05)
            goal_handle.succeed()
            return Fibonacci.Result(sequence=seq)

        ActionServer(n42, Fibonacci, "/fibonacci", execute_cb)
        client = ActionClient(n41, Fibonacci, "/robot42/fibonacci")

        assert client.wait_for_server(timeout_sec=5.0), "Bridged action server was not discovered"

        feedbacks: list[list[int]] = []
        goal_fut = client.send_goal_async(
            Fibonacci.Goal(order=5),
            feedback_callback=lambda fb: feedbacks.append(list(fb.feedback.sequence)),
        )
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not goal_fut.done():
            _spin_both(ex41, ex42, 0.05)
        assert goal_fut.done()
        goal_handle = goal_fut.result()
        assert goal_handle.accepted

        res_fut = goal_handle.get_result_async()
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not res_fut.done():
            _spin_both(ex41, ex42, 0.05)
        assert res_fut.done()
        assert list(res_fut.result().result.sequence) == [0, 1, 1, 2, 3, 5]
        assert len(feedbacks) >= 1
    finally:
        ex41.shutdown()
        ex42.shutdown()
        n41.destroy_node()
        n42.destroy_node()
        ctx41.shutdown()
        ctx42.shutdown()
