"""Threaded and asyncio execution modes."""

import asyncio
import os
import threading
import time

os.environ["BB_ZENOH_CONNECT"] = ""  # in-process only
os.environ.setdefault("BB_DOMAIN_ID", str(500 + os.getpid() % 1000))

import pytest  # noqa: E402
from bitbots_core.msgs.bitbots_localization import ResetFilter  # noqa: E402
from bitbots_core.msgs.bitbots_msgs import Kick  # noqa: E402
from bitbots_core.msgs.geometry_msgs import TransformStamped  # noqa: E402
from bitbots_core.msgs.std_msgs import Int32  # noqa: E402

from bitbots_core import GoalStatus, Node, Qos, run_async  # noqa: E402


def test_threaded_callbacks_run_concurrently():
    node = Node("threaded_server", args=[], mode="threaded")
    client_node = Node("threaded_client", args=[], mode="threaded")
    received: list[int] = []
    during_service: list[int] = []
    release = threading.Event()

    def on_counter(msg: Int32) -> None:
        received.append(msg.data)

    def slow_service(req: ResetFilter.Request) -> ResetFilter.Response:
        start = len(received)
        release.wait(2.0)  # blocks this service's thread only
        during_service.append(len(received) - start)
        return ResetFilter.Response(success=True)

    node.subscribe("/counter", Int32, on_counter, Qos(depth=100))
    node.service("/slow", ResetFilter, slow_service)
    pub = client_node.publisher("/counter", Int32)
    client = client_node.client("/slow", ResetFilter)
    assert client.wait_for_service(2.0)
    time.sleep(0.2)
    future = client.call_async(ResetFilter.Request())
    time.sleep(0.1)
    for i in range(20):
        pub.publish(Int32(data=i))
        time.sleep(0.01)
    release.set()
    assert future.result(timeout=3.0).success
    assert during_service and during_service[0] >= 10, "subscription callbacks must run while the service blocks"
    node.shutdown()
    client_node.shutdown()


def test_threaded_spin_reraises_callback_errors():
    node = Node("threaded_failing", args=[], mode="threaded")

    def fail() -> None:
        raise ValueError("boom")

    node.timer(0.01, fail)
    with pytest.raises(ValueError, match="boom"):
        node._native.spin()


def test_async_mode():
    async def main() -> dict:
        node = Node("async_node", args=[], mode="async")
        other = Node("async_peer", args=[], mode="threaded")
        results: dict = {}

        # Server side in the threaded peer
        other.service("/reset_async", ResetFilter, lambda req: ResetFilter.Response(success=req.init_mode == 3))

        def execute(goal):
            goal.publish_feedback(Kick.Feedback(time_remaining=1.0))
            goal.succeed(Kick.Result(result=Kick.Result.SUCCESS))

        other.action_server("/kick_async", Kick, execute)
        t = TransformStamped(child_frame_id="b")
        t.header.frame_id = "a"
        t.transform.rotation.w = 1.0
        t.transform.translation.x = 2.0
        other.static_tf_broadcaster.send_transform(t)
        pub = other.publisher("/numbers", Int32)

        # Coroutine timer callback
        ticks: list[int] = []

        async def tick() -> None:
            await asyncio.sleep(0)
            ticks.append(1)

        node.timer(0.02, tick)

        sub = node.subscription("/numbers", Int32, Qos(depth=10))
        await asyncio.sleep(0.2)
        pub.publish(Int32(data=7))
        results["msg"] = (await asyncio.wait_for(sub.recv(), 2.0)).data
        tf = await node.tf.lookup_transform_async("a", "b", timeout=2.0)
        results["tf"] = tf.transform.translation.x
        client = node.client("/reset_async", ResetFilter)
        results["service"] = (await client.acall(ResetFilter.Request(init_mode=3))).success
        results["service_future"] = (await client.call_async(ResetFilter.Request(init_mode=1))).success
        action = node.action_client("/kick_async", Kick)
        goal = await action.asend_goal(Kick.Goal(strength=1.0))
        results["action"] = (await goal.aresult(2.0))[0]
        n = 0
        async for _ in node.clock.arate(50):
            n += 1
            if n == 3:
                break
        results["ticks"] = len(ticks)
        node.shutdown()
        await node.run()
        other.shutdown()
        return results

    results = run_async(main)
    assert results["msg"] == 7
    assert results["tf"] == pytest.approx(2.0)
    assert results["service"] is True and results["service_future"] is False
    assert results["action"] == GoalStatus.SUCCEEDED
    assert results["ticks"] >= 2
