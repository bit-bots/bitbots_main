"""
Humanoid control module node (port of the former C++/Python hybrid ``hcm.cpp``).

The joint goals of the motion nodes are forwarded to ``joint_command`` directly in the subscription callbacks,
depending on the current robot state. The decision making (``HardwareControlManager`` with its DSD) is ticked
in the main thread with a fixed rate in clock time.
"""

import math
import threading

from bitbots_core.msgs.bitbots_msgs import Animation, JointCommand, RobotControlState
from bitbots_core.msgs.builtin_interfaces import Time as TimeMsg
from bitbots_core.msgs.sensor_msgs import Imu, JointState

from bitbots_core import Node, Time
from bitbots_hcm.humanoid_control_module import HardwareControlManager

# Walk goals that change less than this (per joint) are not considered as motion
SIGNIFICANT_MOTION_THRESHOLD = 0.5 * math.pi / 180.0


class HcmNode:
    def __init__(self, node: Node):
        self.node = node
        self.hcm_py = HardwareControlManager(node)
        self.current_state: int = RobotControlState.STARTUP
        self.current_imu: Imu | None = None
        self.current_joint_state: JointState | None = None
        self.last_walking_time: TimeMsg | None = None
        self.last_significant_walk_motion_time: TimeMsg | None = None
        self.last_walk_command: JointCommand | None = None
        self.last_animation_goal_time: TimeMsg | None = None
        self.last_kick_goal_time: TimeMsg | None = None

        self.pub_controller_command = node.publisher("joint_command", JointCommand, 1)
        self.pub_robot_state = node.publisher("robot_state", RobotControlState, 1)
        node.subscribe("animation", Animation, self.animation_callback, 1)
        node.subscribe("head_motor_goals", JointCommand, self.head_goal_callback, 1)
        node.subscribe("record_motor_goals", JointCommand, self.record_goal_callback, 1)
        node.subscribe("walking_motor_goals", JointCommand, self.walking_goal_callback, 1)
        node.subscribe("kick_motor_goals", JointCommand, self.kick_goal_callback, 1)
        node.subscribe("getup_motor_goals", JointCommand, self.getup_goal_callback, 1)
        node.subscribe("joint_states", JointState, self.joint_state_callback, 1)
        node.subscribe("imu/data", Imu, self.imu_callback, 1)

    def animation_callback(self, msg: Animation) -> None:
        self.last_animation_goal_time = msg.joint_command.header.stamp
        if len(msg.joint_command.positions) > 0 and (
            self.current_state in (RobotControlState.ANIMATION_RUNNING, RobotControlState.RECORD) or msg.from_hcm
        ):
            self.pub_controller_command.publish(msg.joint_command)

    def head_goal_callback(self, msg: JointCommand) -> None:
        if self.current_state in (RobotControlState.CONTROLLABLE, RobotControlState.WALKING):
            self.pub_controller_command.publish(msg)

    def record_goal_callback(self, msg: JointCommand) -> None:
        if len(msg.joint_names) == 0 and self.current_state == RobotControlState.RECORD:
            self.pub_controller_command.publish(msg)

    def walking_goal_callback(self, msg: JointCommand) -> None:
        self.last_walking_time = msg.header.stamp
        last = self.last_walk_command
        if last is not None and len(msg.positions) == len(last.positions):
            for current, previous in zip(msg.positions, last.positions, strict=True):
                if abs(current - previous) > SIGNIFICANT_MOTION_THRESHOLD:
                    self.last_significant_walk_motion_time = msg.header.stamp
                    break
        self.last_walk_command = msg
        if self.current_state in (RobotControlState.CONTROLLABLE, RobotControlState.WALKING):
            self.pub_controller_command.publish(msg)

    def kick_goal_callback(self, msg: JointCommand) -> None:
        self.last_kick_goal_time = msg.header.stamp
        if self.current_state in (RobotControlState.CONTROLLABLE, RobotControlState.KICKING):
            self.pub_controller_command.publish(msg)

    def getup_goal_callback(self, msg: JointCommand) -> None:
        if self.current_state == RobotControlState.GETTING_UP:
            self.pub_controller_command.publish(msg)

    def joint_state_callback(self, msg: JointState) -> None:
        self.current_joint_state = msg

    def imu_callback(self, msg: Imu) -> None:
        self.current_imu = msg

    def tick(self) -> None:
        if self.current_imu is not None:
            self.hcm_py.set_imu(self.current_imu)
        if self.current_joint_state is not None:
            self.hcm_py.set_current_joint_state(self.current_joint_state)
        if self.last_walking_time is not None:
            self.hcm_py.set_last_walking_goal_time(self.last_walking_time)
        if self.last_significant_walk_motion_time is not None:
            self.hcm_py.set_last_significant_walk_motion_time(self.last_significant_walk_motion_time)
        if self.last_animation_goal_time is not None:
            self.hcm_py.set_last_animation_goal_time(self.last_animation_goal_time)
        if self.last_kick_goal_time is not None:
            self.hcm_py.set_last_kick_goal_time(self.last_kick_goal_time)
        self.hcm_py.tick()
        self.current_state = int(self.hcm_py.get_state())
        self.pub_robot_state.publish(RobotControlState(state=self.current_state))


def main():
    # Callbacks (goal forwarding and the HCM's own subscriptions) run on one thread like the former events
    # executor, the decision making ticks in the main thread
    node = Node("hcm", mode="single")
    hcm = HcmNode(node)
    spin_thread = threading.Thread(target=node.spin, daemon=True)
    spin_thread.start()
    last_time: Time = node.now()
    period = 1.0 / 100.0
    try:
        while node.ok():
            current_time = node.now()
            # Only tick when the clock advanced (simulation time may be paused)
            if current_time > last_time:
                last_time = current_time
                hcm.tick()
                node.clock.sleep(period)
            else:
                node.clock.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()


if __name__ == "__main__":
    main()
