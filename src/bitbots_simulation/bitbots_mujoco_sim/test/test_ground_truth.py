from bitbots_mujoco_sim.ground_truth import GroundTruthPairer
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, PoseArray, PoseStamped

STEP_NS = 10_000_000


def make_observer(step: int) -> PoseStamped:
    msg = PoseStamped()
    msg.header.stamp = TimeMsg(sec=0, nanosec=step * STEP_NS)
    msg.pose.position.x = 0.003 * step
    return msg


def make_robots(step: int) -> PoseArray:
    msg = PoseArray()
    msg.header.stamp = TimeMsg(sec=0, nanosec=step * STEP_NS)
    pose = Pose()
    pose.position.x = 0.003 * step
    msg.poses = [pose]
    return msg


def test_only_pairs_poses_of_a_moving_robot_from_the_same_step():
    pairer = GroundTruthPairer()
    assert pairer.add_robots(make_robots(1)) is None
    # The robots of the next step overtake the observer pose
    assert pairer.add_robots(make_robots(2)) is None
    for step in (1, 2):
        pair = pairer.add_observer(make_observer(step))
        assert pair is not None
        observer, robots = pair
        assert observer.pose.position.x == robots[0].position.x == 0.003 * step


def test_pairs_with_a_constant_lag_between_the_topics():
    pairer = GroundTruthPairer()
    lag = 3
    pairs = []
    for step in range(20):
        pairer.add_observer(make_observer(step))
        if step >= lag:
            pairs.append(pairer.add_robots(make_robots(step - lag)))
    assert all(pair is not None for pair in pairs)
    assert not pairer.stalled


def test_reports_stall_and_recovers_after_simulator_restart():
    pairer = GroundTruthPairer()
    for step in range(100, 120):
        assert pairer.add_observer(make_observer(step)) is None
    assert pairer.stalled

    # The time starts again from the beginning
    assert pairer.add_robots(make_robots(0)) is None
    assert pairer.add_observer(make_observer(0)) is not None
    assert not pairer.stalled
