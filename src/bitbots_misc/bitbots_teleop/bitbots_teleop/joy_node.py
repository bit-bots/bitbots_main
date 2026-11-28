#!/usr/bin/env python3

import copy
import math
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.node import Node
from sensor_msgs.msg import Joy

from bitbots_msgs.action import Kick
from bitbots_msgs.msg import TTS, HeadMode, JointCommand


def compute_kick_from_stick(
    raw_x: float,
    raw_y: float,
    deadzone: float,
    min_strength: float,
    max_strength: float,
) -> Optional[tuple[float, float, float]]:
    """Compute unit kick direction (x, y) in robot frame and kick strength from joystick axes.

    Returns None when the stick deflection magnitude is within the deadzone.
    """
    if not (0.0 <= deadzone < 1.0):
        raise ValueError(f"Kick deadzone must satisfy 0.0 <= deadzone < 1.0, got {deadzone}")
    if not (0.0 <= min_strength <= max_strength):
        raise ValueError(
            f"Kick strength range must satisfy 0.0 <= min_strength <= max_strength, got [{min_strength}, {max_strength}]"
        )

    magnitude = math.hypot(raw_x, raw_y)
    if magnitude <= deadzone:
        return None

    dir_x = raw_x / magnitude
    dir_y = raw_y / magnitude
    clamped_magnitude = min(magnitude, 1.0)
    normalized = (clamped_magnitude - deadzone) / (1.0 - deadzone)
    strength = min_strength + normalized * (max_strength - min_strength)
    return (dir_x, dir_y, strength)


class JoyNode(Node):
    """This node controls the robot via a gamepad."""

    # TODO read max values from config

    def __init__(self):
        super().__init__("joy_node")

        self.declare_parameter("type", "noname")
        self.declare_parameter("head", False)

        for controller_type in ["noname", "xbox"]:
            self.declare_parameter(f"{controller_type}.walking.gain_x", 0.0)
            self.declare_parameter(f"{controller_type}.walking.stick_x", 0)
            self.declare_parameter(f"{controller_type}.walking.gain_y", 0.0)
            self.declare_parameter(f"{controller_type}.walking.stick_y", 0)
            self.declare_parameter(f"{controller_type}.walking.stick_left", 0)
            self.declare_parameter(f"{controller_type}.walking.stick_right", 0)
            self.declare_parameter(f"{controller_type}.walking.duo_turn", False)
            self.declare_parameter(f"{controller_type}.walking.gain_turn", 0.0)
            self.declare_parameter(f"{controller_type}.walking.btn_full_stop", 0)
            self.declare_parameter(f"{controller_type}.head.gain_pitch", 0.0)
            self.declare_parameter(f"{controller_type}.head.stick_pitch", 0)
            self.declare_parameter(f"{controller_type}.head.gain_yaw", 0.0)
            self.declare_parameter(f"{controller_type}.head.stick_yaw", 0)
            self.declare_parameter(f"{controller_type}.kick.btn_kick", 5)
            self.declare_parameter(f"{controller_type}.kick.stick_x", 4)
            self.declare_parameter(f"{controller_type}.kick.stick_y", 3)
            self.declare_parameter(f"{controller_type}.kick.deadzone", 0.1)
            self.declare_parameter(f"{controller_type}.kick.min_strength", 1.0)
            self.declare_parameter(f"{controller_type}.kick.max_strength", 5.0)
            self.declare_parameter(f"{controller_type}.kick.timeout", -1.0)
            self.declare_parameter(f"{controller_type}.misc.btn_cheering", 0)
            self.declare_parameter(f"{controller_type}.misc.btn_say", 0)

        selected_controller_type = self.get_parameter("type").get_parameter_value().string_value

        self.config = {}
        self.config["walking"] = {
            "gain_x": self.get_parameter(f"{selected_controller_type}.walking.gain_x")
            .get_parameter_value()
            .double_value,
            "stick_x": self.get_parameter(f"{selected_controller_type}.walking.stick_x")
            .get_parameter_value()
            .integer_value,
            "gain_y": self.get_parameter(f"{selected_controller_type}.walking.gain_y")
            .get_parameter_value()
            .double_value,
            "stick_y": self.get_parameter(f"{selected_controller_type}.walking.stick_y")
            .get_parameter_value()
            .integer_value,
            "stick_right": self.get_parameter(f"{selected_controller_type}.walking.stick_right")
            .get_parameter_value()
            .integer_value,
            "stick_left": self.get_parameter(f"{selected_controller_type}.walking.stick_left")
            .get_parameter_value()
            .integer_value,
            "duo_turn": self.get_parameter(f"{selected_controller_type}.walking.duo_turn")
            .get_parameter_value()
            .bool_value,
            "gain_turn": self.get_parameter(f"{selected_controller_type}.walking.gain_turn")
            .get_parameter_value()
            .double_value,
            "btn_full_stop": self.get_parameter(f"{selected_controller_type}.walking.btn_full_stop")
            .get_parameter_value()
            .integer_value,
        }

        self.config["head"] = {
            "gain_pitch": self.get_parameter(f"{selected_controller_type}.head.gain_pitch")
            .get_parameter_value()
            .double_value,
            "stick_pitch": self.get_parameter(f"{selected_controller_type}.head.stick_pitch")
            .get_parameter_value()
            .integer_value,
            "gain_yaw": self.get_parameter(f"{selected_controller_type}.head.gain_yaw")
            .get_parameter_value()
            .double_value,
            "stick_yaw": self.get_parameter(f"{selected_controller_type}.head.stick_yaw")
            .get_parameter_value()
            .integer_value,
        }
        self.config["kick"] = {
            "btn_kick": self.get_parameter(f"{selected_controller_type}.kick.btn_kick")
            .get_parameter_value()
            .integer_value,
            "stick_x": self.get_parameter(f"{selected_controller_type}.kick.stick_x")
            .get_parameter_value()
            .integer_value,
            "stick_y": self.get_parameter(f"{selected_controller_type}.kick.stick_y")
            .get_parameter_value()
            .integer_value,
            "deadzone": self.get_parameter(f"{selected_controller_type}.kick.deadzone")
            .get_parameter_value()
            .double_value,
            "min_strength": self.get_parameter(f"{selected_controller_type}.kick.min_strength")
            .get_parameter_value()
            .double_value,
            "max_strength": self.get_parameter(f"{selected_controller_type}.kick.max_strength")
            .get_parameter_value()
            .double_value,
            "timeout": self.get_parameter(f"{selected_controller_type}.kick.timeout")
            .get_parameter_value()
            .double_value,
        }
        self._validate_kick_config(self.config["kick"])

        self.config["misc"] = {
            "btn_cheering": self.get_parameter(f"{selected_controller_type}.misc.btn_cheering")
            .get_parameter_value()
            .integer_value,
            "btn_say": self.get_parameter(f"{selected_controller_type}.misc.btn_say")
            .get_parameter_value()
            .integer_value,
        }

        print(self.config)

        # --- Initialize Topics ---
        self.create_subscription(Joy, "joy", self.joy_cb, 1)
        self.speak_pub = self.create_publisher(TTS, "speak", 1)
        self.speak_msg = TTS()

        self.speak_msg.priority = 1

        self.walk_publisher = self.create_publisher(Twist, "cmd_vel", 1)

        self.walk_msg = Twist()
        self.last_walk_msg = Twist()

        self.walk_msg.linear.x = 0.0
        self.walk_msg.linear.y = 0.0
        self.walk_msg.linear.z = 0.0

        self.walk_msg.angular.x = 0.0
        self.walk_msg.angular.y = 0.0
        self.walk_msg.angular.z = 0.0

        self.head_pub = self.create_publisher(JointCommand, "head_motor_goals", 1)

        self.head_mode_pub = self.create_publisher(HeadMode, "head_mode", 1)

        self.head_msg = JointCommand()
        self.head_msg.max_torques = [-1.0] * 2
        self.head_msg.velocities = [5.0] * 2
        self.head_msg.accelerations = [40.0] * 2

        self.head_modes = HeadMode()

        # --- init RL kick action client ---
        self._kick_client = ActionClient(self, Kick, "rl_kick")
        self._kick_in_flight = False
        self._active_kick_goal_handle = None
        self._last_kick_btn_pressed = False

        # --- init animation action ---
        # self.anim_client = ActionClient(self, PlayAnimationAction, 'animation')
        # self.anim_goal = PlayAnimationAction.Goal()
        # self.anim_goal.hcm = False

        # first_try = self.anim_client.wait_for_server(Duration(seconds=1))

        # if not first_try:
        #    self.get_logger().error(
        #        "Animation Action Server not running! Teleop can not work without animation action server. "
        #        "Will now wait until server is accessible!")
        # self.anim_client.wait_for_server()
        # self.get_logger().warn("Animation server running, will go on.")

    @staticmethod
    def _validate_kick_config(kick_cfg: dict) -> None:
        for key in ("btn_kick", "stick_x", "stick_y"):
            if kick_cfg[key] < 0:
                raise ValueError(f"Kick parameter '{key}' must be non-negative, got {kick_cfg[key]}")
        if not (0.0 <= kick_cfg["deadzone"] < 1.0):
            raise ValueError(f"Kick deadzone must satisfy 0.0 <= deadzone < 1.0, got {kick_cfg['deadzone']}")
        if kick_cfg["min_strength"] < 0.0 or kick_cfg["max_strength"] < kick_cfg["min_strength"]:
            raise ValueError(
                f"Kick strength range must satisfy 0.0 <= min_strength <= max_strength, "
                f"got [{kick_cfg['min_strength']}, {kick_cfg['max_strength']}]"
            )

    def trigger_rl_kick(self, msg: Joy) -> bool:
        """Send an rl_kick action goal using the configured kick joystick for direction and strength."""
        if self._kick_in_flight:
            self.get_logger().warning("RL kick already in flight; ignoring kick trigger.")
            return False

        kick_cfg = self.config["kick"]
        stick_x_idx = kick_cfg["stick_x"]
        stick_y_idx = kick_cfg["stick_y"]
        if stick_x_idx >= len(msg.axes) or stick_y_idx >= len(msg.axes):
            self.get_logger().error(
                f"Joy message has {len(msg.axes)} axes; cannot read configured kick axes "
                f"(stick_x={stick_x_idx}, stick_y={stick_y_idx})."
            )
            return False

        raw_x = float(msg.axes[stick_x_idx])
        raw_y = float(msg.axes[stick_y_idx])
        if not (math.isfinite(raw_x) and math.isfinite(raw_y)):
            self.get_logger().error(f"Non-finite kick joystick input received (x={raw_x}, y={raw_y}); ignoring kick.")
            return False

        kick_cmd = compute_kick_from_stick(
            raw_x,
            raw_y,
            kick_cfg["deadzone"],
            kick_cfg["min_strength"],
            kick_cfg["max_strength"],
        )
        if kick_cmd is None:
            self.get_logger().info("Kick button pressed with kick joystick centered; ignoring kick.")
            return False

        if not self._kick_client.server_is_ready():
            self.get_logger().error("RL kick action server 'rl_kick' is not available; cannot trigger kick.")
            return False

        dir_x, dir_y, strength = kick_cmd
        goal = Kick.Goal()
        goal.x = float(dir_x)
        goal.y = float(dir_y)
        goal.strength = float(strength)
        goal.timeout = float(kick_cfg["timeout"])

        angle_deg = math.degrees(math.atan2(goal.y, goal.x))
        self.get_logger().info(
            f"Sending rl_kick goal: angle={angle_deg:+.1f} deg "
            f"(x={goal.x:+.3f}, y={goal.y:+.3f}), strength={goal.strength:.2f}, timeout={goal.timeout:.2f}"
        )

        self._kick_in_flight = True
        send_future = self._kick_client.send_goal_async(goal)
        send_future.add_done_callback(self._kick_goal_response_cb)
        return True

    def _kick_goal_response_cb(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f"Failed to send rl_kick goal: {e}")
            self._kick_in_flight = False
            self._active_kick_goal_handle = None
            return

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warning("RL kick goal was rejected by 'rl_kick' action server.")
            self._kick_in_flight = False
            self._active_kick_goal_handle = None
            return

        self._active_kick_goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._kick_result_cb)

    def _kick_result_cb(self, future) -> None:
        self._kick_in_flight = False
        self._active_kick_goal_handle = None
        try:
            wrapped_result = future.result()
        except Exception as e:
            self.get_logger().error(f"Failed to retrieve rl_kick result: {e}")
            return

        result_code = wrapped_result.result.result
        if result_code == Kick.Result.SUCCESS:
            self.get_logger().info("RL kick finished successfully.")
        else:
            self.get_logger().warning(f"RL kick ended with result code {result_code}.")

    def cancel_active_kick(self) -> None:
        if self._active_kick_goal_handle is not None:
            self.get_logger().info("Full stop pressed; canceling active rl_kick goal.")
            self._active_kick_goal_handle.cancel_goal_async()
            self._active_kick_goal_handle = None

    def play_animation(self, name):
        return
        self.anim_goal.animation = name
        self.anim_client.send_goal_async(self.anim_goal)
        self.anim_client.wait_for_result()

    def send_text(self, text):
        self.speak_msg.text = text
        self.speak_pub.publish(self.speak_msg)
        # don't send it multiple times
        self.get_clock().sleep_for(Duration(seconds=0.1))

    def set_head_mode(self, mode):
        msg = HeadMode()
        msg.head_mode = mode
        self.head_mode_pub.publish(msg)

    def denormalize_joy(self, gain, axis, msg: Joy, deadzone=0.0):
        if abs(msg.axes[axis]) > deadzone:
            return gain * msg.axes[axis]
        else:
            return 0

    def joy_cb(self, msg: Joy):
        # forward and sideward walking with left joystick
        self.walk_msg.linear.x = float(
            self.denormalize_joy(self.config["walking"]["gain_x"], self.config["walking"]["stick_x"], msg, 0.01)
        )
        self.walk_msg.linear.y = float(
            self.denormalize_joy(self.config["walking"]["gain_y"], self.config["walking"]["stick_y"], msg, 0.01)
        )

        # angular walking with shoulder buttons
        turn = msg.axes[self.config["walking"]["stick_left"]]
        if self.config["walking"]["duo_turn"]:
            turn -= msg.axes[self.config["walking"]["stick_right"]]
            turn /= 2 # renormalize
        turn *= self.config["walking"]["gain_turn"]

        if turn != 0:
            self.walk_msg.angular.z = float(turn)
        else:
            self.walk_msg.angular.z = 0.0

        # Perform full stop (finish step but do not move afterwards)
        full_stop_pressed = msg.buttons[self.config["walking"]["btn_full_stop"]] == 1
        if full_stop_pressed:
            self.walk_msg.linear.x = 0.0
            self.walk_msg.linear.y = 0.0
            self.walk_msg.linear.z = 0.0
            self.walk_msg.angular.z = 0.0
            self.walk_msg.angular.x = -1.0
            # Publish seperatly as we only want to publish the pressing not the releasing
            self.walk_publisher.publish(self.walk_msg)
            self.cancel_active_kick()
        else:
            # Undo full stop
            self.walk_msg.angular.x = 0.0

        # only publish changes
        if self.walk_msg.linear != self.last_walk_msg.linear or self.walk_msg.angular.z != self.last_walk_msg.angular.z:
            self.walk_publisher.publish(self.walk_msg)
        self.last_walk_msg = copy.deepcopy(self.walk_msg)

        # head movement with right joystick
        if self.get_parameter("head").get_parameter_value().bool_value:
            self.set_head_mode(HeadMode.DONT_MOVE)
            yaw_goal = float(
                self.denormalize_joy(self.config["head"]["gain_yaw"], self.config["head"]["stick_yaw"], msg, -1)
            )
            pitch_goal = float(
                self.denormalize_joy(self.config["head"]["gain_pitch"], self.config["head"]["stick_pitch"], msg, -1)
            )

            self.head_msg.joint_names = ["head_yaw_joint", "head_pitch_joint"]
            self.head_msg.positions = [yaw_goal, pitch_goal]
            self.head_pub.publish(self.head_msg)

        kick_btn_idx = self.config["kick"]["btn_kick"]
        if kick_btn_idx >= len(msg.buttons):
            self.get_logger().error(
                f"Joy message has {len(msg.buttons)} buttons; cannot read configured kick button "
                f"(btn_kick={kick_btn_idx}).",
                throttle_duration_sec=5.0,
            )
        else:
            kick_btn_pressed = bool(msg.buttons[kick_btn_idx])
            if not full_stop_pressed and kick_btn_pressed and not self._last_kick_btn_pressed:
                self.trigger_rl_kick(msg)
            self._last_kick_btn_pressed = kick_btn_pressed

        if msg.buttons[self.config["misc"]["btn_cheering"]]:
            self.play_animation("cheering")
        elif msg.buttons[self.config["misc"]["btn_say"]]:
            self.send_text("Goal!")


def main():
    rclpy.init(args=None)
    node = JoyNode()

    executor = EventsExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass

    node.destroy_node()
