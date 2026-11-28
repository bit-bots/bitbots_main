#!/usr/bin/env python3
import sys

from bitbots_core.msgs.bitbots_msgs import PlayAnimation

from bitbots_core import Node


def anim_run(anim=None, hcm=False):
    # Callbacks run on their own threads (threaded mode), so no executor thread is needed
    node = Node("run_animation", args=[])

    anim_client = node.action_client("animation", PlayAnimation)

    if anim is None or anim == "":
        node.log.warning("Tried to play an animation with an empty name!")
        return False

    first_try = anim_client.wait_for_server(3.0)

    if not first_try:
        node.log.error(
            "Animation Action Server not running! Motion can not work without animation action server. "
            "Will now wait until server is accessible!"
        )
        while not anim_client.wait_for_server(1.0):
            pass
        node.log.warning("Animation server now running, hcm will go on.")

    goal = PlayAnimation.Goal()
    goal.animation = anim
    goal.hcm = hcm

    print(f"Sending animation {anim} to {'hcm' if hcm else 'motion'}.")
    _, state = anim_client.send_goal(goal).result()

    print(f"Animation {anim} {['failed', 'successfully finished'][int(state.successful)]}.")

    node.shutdown()


if __name__ == "__main__":
    # run with "python src/bitbots_motion/bitbots_animation_server/scripts/run_animation.py NAME [hcm]"
    if len(sys.argv) > 1:
        # Support for _anim:=NAME -style execution for legacy reasons
        if sys.argv[1].startswith("_anim:=") or sys.argv[1].startswith("anim:="):
            anim_run(sys.argv[1].split(":=")[1], "hcm" in sys.argv)
        else:
            anim_run(sys.argv[1], "hcm" in sys.argv)
