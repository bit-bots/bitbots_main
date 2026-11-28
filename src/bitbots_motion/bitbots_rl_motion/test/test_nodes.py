"""Every RL node starts with its configuration (parameters validated, ONNX model loaded)."""

import os
from pathlib import Path

os.environ["BB_ZENOH_CONNECT"] = ""  # in-process only
os.environ.setdefault("BB_DOMAIN_ID", str(600 + os.getpid() % 1000))

import pytest  # noqa: E402

from bitbots_rl_motion.nodes.kick_ball_node import KickBallNode  # noqa: E402
from bitbots_rl_motion.nodes.mjlab_getup_node import MjLabGetupNode  # noqa: E402
from bitbots_rl_motion.nodes.mjlab_walk_node import MjLabWalkNode  # noqa: E402
from bitbots_rl_motion.nodes.walk_node import WalkNode  # noqa: E402

CONFIGS = Path(__file__).resolve().parents[1] / "configs"


@pytest.mark.parametrize(
    ("node_class", "config"),
    [
        (WalkNode, "playground_walk_model.yaml"),
        (MjLabWalkNode, "mjlab_walk_model.yaml"),
        (MjLabGetupNode, "mjlab_getup_model.yaml"),
        (KickBallNode, "kick_ball_model.yaml"),
    ],
)
def test_node_starts_with_config(node_class, config, monkeypatch):
    monkeypatch.setattr("sys.argv", ["node", "--params-file", str(CONFIGS / config)])
    node = node_class()
    try:
        joints = node.config.joints
        n = len(joints.ordered_relevant_joint_names)
        assert n > 0 and len(joints.kp) == n and len(joints.action_scales) == n
        assert node._onnx_session is not None
        assert node.config.phase.control_dt > 0
    finally:
        node.shutdown()
