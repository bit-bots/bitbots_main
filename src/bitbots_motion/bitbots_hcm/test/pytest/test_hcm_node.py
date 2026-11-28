"""The HCM starts with its configuration and routes joint goals by robot state."""

import os
from pathlib import Path

os.environ["BB_ZENOH_CONNECT"] = ""  # in-process only
os.environ.setdefault("BB_DOMAIN_ID", str(700 + os.getpid() % 1000))

from bitbots_core.msgs.bitbots_msgs import JointCommand, RobotControlState  # noqa: E402
from bitbots_hcm.hcm import HcmNode  # noqa: E402

from bitbots_core import Node  # noqa: E402

CONFIG = Path(__file__).resolve().parents[2] / "config" / "hcm_piplus.yaml"


def test_hcm_starts_and_routes_goals():
    node = Node("hcm", args=["--params-file", str(CONFIG), "-p", "simulation_active:=true"], mode="single")
    try:
        hcm = HcmNode(node)
        assert node.config.animations.walk_ready == "walkready"
        assert node.config.simulation_active is True
        forwarded = []
        hcm.pub_controller_command = type("P", (), {"publish": staticmethod(forwarded.append)})()
        goal = JointCommand(joint_names=["a"], positions=[0.1])
        hcm.current_state = RobotControlState.STARTUP
        hcm.walking_goal_callback(goal)
        assert forwarded == []  # not forwarded while starting up
        hcm.current_state = RobotControlState.WALKING
        hcm.walking_goal_callback(goal.replace(positions=[0.2]))
        assert len(forwarded) == 1
        assert hcm.last_significant_walk_motion_time is not None
        hcm.tick()  # one DSD update must work
        assert isinstance(hcm.current_state, int)
    finally:
        node.shutdown()


def test_complain_speaks_with_core_publisher():
    """The fallen branch complains before waiting; a failing speak action blocked standing up."""
    from bitbots_core.msgs.bitbots_msgs import TTS
    from bitbots_hcm.hcm_dsd.actions.speak import Complain, Speak

    node = Node("hcm_speak_test", args=[], mode="single")
    try:
        blackboard = type("Blackboard", (), {"node": node, "speak_publisher": node.publisher("speak", TTS, 10)})()
        popped = []
        for cls, params in ((Speak, {"text": "hello_world"}), (Complain, {})):
            action = cls(blackboard, None, params)
            action.pop = lambda: popped.append(True)
            action.perform()
        assert len(popped) == 2
    finally:
        node.shutdown()
