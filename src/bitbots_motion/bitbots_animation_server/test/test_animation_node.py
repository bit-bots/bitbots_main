"""The animation server loads all animations of the robot and checks goals."""

import os

os.environ["BB_ZENOH_CONNECT"] = ""  # in-process only
os.environ.setdefault("BB_DOMAIN_ID", str(800 + os.getpid() % 1000))

from bitbots_animation_server.animation_node import AnimationNode  # noqa: E402
from bitbots_core.msgs.bitbots_msgs import PlayAnimation  # noqa: E402


def test_animations_load_and_goals_are_checked(monkeypatch):
    monkeypatch.setattr("sys.argv", ["animation_node"])
    node = AnimationNode()
    try:
        assert "walkready" in node.animation_cache
        assert node.goal_cb(PlayAnimation.Goal(animation="walkready", hcm=True))
        assert not node.goal_cb(PlayAnimation.Goal(animation="does_not_exist", hcm=True))
    finally:
        node.shutdown()
