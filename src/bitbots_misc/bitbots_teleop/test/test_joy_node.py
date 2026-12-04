import math
from pathlib import Path
from unittest.mock import MagicMock

import pytest
import rclpy
import yaml
from bitbots_teleop.joy_node import HeadControlMode, JoyNode, compute_kick_from_stick
from rclpy.parameter import Parameter
from sensor_msgs.msg import Joy

from bitbots_msgs.action import Kick, PlayAnimation
from bitbots_msgs.msg import HeadMode


class _FakeFuture:
    def __init__(self, result_value=None):
        self._result_value = result_value
        self._callbacks = []
        self._done = False

    def add_done_callback(self, cb):
        self._callbacks.append(cb)
        if self._done:
            cb(self)

    def set_result(self, result_value):
        self._result_value = result_value
        self._done = True
        for cb in list(self._callbacks):
            cb(self)

    def result(self):
        return self._result_value


def _make_joy(axes=None, buttons=None) -> Joy:
    msg = Joy()
    msg.axes = list(axes) if axes is not None else [0.0] * 8
    msg.buttons = list(buttons) if buttons is not None else [0] * 11
    return msg


def test_compute_kick_from_stick_exact_zero():
    assert compute_kick_from_stick(0.0, 0.0, 1.0, 5.0) is None
    # Non-zero inputs are not filtered out by a deadzone in joy_node
    res = compute_kick_from_stick(0.05, 0.0, 1.0, 5.0)
    assert res is not None
    assert res == pytest.approx((1.0, 0.0, 1.2))


def test_compute_kick_from_stick_cardinal_directions():
    # +x forward
    res = compute_kick_from_stick(1.0, 0.0, 1.0, 5.0)
    assert res is not None
    assert res == pytest.approx((1.0, 0.0, 5.0))

    # +y left
    res = compute_kick_from_stick(0.0, 1.0, 1.0, 5.0)
    assert res is not None
    assert res == pytest.approx((0.0, 1.0, 5.0))

    # -y right
    res = compute_kick_from_stick(0.0, -1.0, 1.0, 5.0)
    assert res is not None
    assert res == pytest.approx((0.0, -1.0, 5.0))

    # -x backward
    res = compute_kick_from_stick(-1.0, 0.0, 1.0, 5.0)
    assert res is not None
    assert res == pytest.approx((-1.0, 0.0, 5.0))


def test_compute_kick_from_stick_linear_strength_and_diagonal_clamp():
    # Midpoint magnitude=0.5 -> strength=3.0
    res = compute_kick_from_stick(0.5, 0.0, 1.0, 5.0)
    assert res is not None
    assert res == pytest.approx((1.0, 0.0, 3.0))

    # Square-gated diagonal (1.0, 1.0) has magnitude sqrt(2) > 1.0 -> clamped to max_strength
    res = compute_kick_from_stick(1.0, 1.0, 1.0, 5.0)
    assert res is not None
    expected_coord = math.sqrt(0.5)
    assert res == pytest.approx((expected_coord, expected_coord, 5.0))


def test_compute_kick_from_stick_invalid_parameters():
    with pytest.raises(ValueError):
        compute_kick_from_stick(1.0, 0.0, -1.0, 5.0)
    with pytest.raises(ValueError):
        compute_kick_from_stick(1.0, 0.0, 5.0, 1.0)


@pytest.fixture
def rclpy_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _create_node_with_mock_client(controller_type: str = "xbox"):
    node = JoyNode()
    # Replace controller type config via defaults (xbox/noname share default kick config)
    assert node.config["kick"]["btn_kick"] == 5
    mock_client = MagicMock()
    mock_client.server_is_ready.return_value = True
    node._kick_client = mock_client
    mock_anim_client = MagicMock()
    mock_anim_client.server_is_ready.return_value = True
    node._anim_client = mock_anim_client
    mock_sit_client = MagicMock()
    mock_sit_client.service_is_ready.return_value = True
    node._sit_client = mock_sit_client
    return node, mock_client


def test_joy_node_rl_kick_rising_edge_and_lifecycle(rclpy_context):
    node, mock_client = _create_node_with_mock_client()
    try:
        send_future = _FakeFuture()
        result_future = _FakeFuture()
        goal_handle = MagicMock()
        goal_handle.accepted = True
        goal_handle.get_result_async.return_value = result_future
        mock_client.send_goal_async.return_value = send_future

        # Press kick with stick deflected halfway forward (x=0.5, y=0.0)
        axes = [0.0] * 8
        axes[4] = 0.5  # stick_x (+forward)
        axes[3] = 0.0  # stick_y (+left)
        buttons = [0] * 11
        buttons[5] = 1  # btn_kick

        node.joy_cb(_make_joy(axes=axes, buttons=buttons))
        assert mock_client.send_goal_async.call_count == 1
        sent_goal = mock_client.send_goal_async.call_args[0][0]
        assert isinstance(sent_goal, Kick.Goal)
        assert sent_goal.x == pytest.approx(1.0)
        assert sent_goal.y == pytest.approx(0.0)
        assert sent_goal.strength == pytest.approx(3.0)
        assert sent_goal.timeout == pytest.approx(-1.0)
        assert node._kick_in_flight is True

        # Holding button down must not send another goal
        node.joy_cb(_make_joy(axes=axes, buttons=buttons))
        assert mock_client.send_goal_async.call_count == 1

        # Releasing and pressing again while kick is still in flight must be ignored
        node.joy_cb(_make_joy(axes=axes, buttons=[0] * 11))
        node.joy_cb(_make_joy(axes=axes, buttons=buttons))
        assert mock_client.send_goal_async.call_count == 1

        # Complete the kick goal
        send_future.set_result(goal_handle)
        wrapped_result = MagicMock()
        wrapped_result.result = Kick.Result(result=Kick.Result.SUCCESS)
        result_future.set_result(wrapped_result)
        assert node._kick_in_flight is False

        # Releasing and pressing again now triggers a new kick
        mock_client.send_goal_async.return_value = _FakeFuture()
        node.joy_cb(_make_joy(axes=axes, buttons=[0] * 11))
        axes[4] = 0.0
        axes[3] = 1.0  # full left
        node.joy_cb(_make_joy(axes=axes, buttons=buttons))
        assert mock_client.send_goal_async.call_count == 2
        second_goal = mock_client.send_goal_async.call_args[0][0]
        assert second_goal.x == pytest.approx(0.0)
        assert second_goal.y == pytest.approx(1.0)
        assert second_goal.strength == pytest.approx(5.0)
    finally:
        node.destroy_node()


def test_joy_node_ignores_centered_stick_and_unavailable_server(rclpy_context):
    node, mock_client = _create_node_with_mock_client()
    try:
        buttons = [0] * 11
        buttons[5] = 1

        # Centered stick -> ignored
        node.joy_cb(_make_joy(axes=[0.0] * 8, buttons=buttons))
        assert mock_client.send_goal_async.call_count == 0
        assert node._kick_in_flight is False

        # Release button, deflect stick, but server unavailable -> dropped cleanly
        node.joy_cb(_make_joy(axes=[0.0] * 8, buttons=[0] * 11))
        mock_client.server_is_ready.return_value = False
        axes = [0.0] * 8
        axes[4] = 1.0
        node.joy_cb(_make_joy(axes=axes, buttons=buttons))
        assert mock_client.send_goal_async.call_count == 0
        assert node._kick_in_flight is False

        # Once server becomes ready, next button press succeeds
        node.joy_cb(_make_joy(axes=axes, buttons=[0] * 11))
        mock_client.server_is_ready.return_value = True
        mock_client.send_goal_async.return_value = _FakeFuture()
        node.joy_cb(_make_joy(axes=axes, buttons=buttons))
        assert mock_client.send_goal_async.call_count == 1
    finally:
        node.destroy_node()


def test_joy_node_full_stop_cancels_active_kick(rclpy_context):
    node, mock_client = _create_node_with_mock_client()
    try:
        send_future = _FakeFuture()
        result_future = _FakeFuture()
        goal_handle = MagicMock()
        goal_handle.accepted = True
        goal_handle.get_result_async.return_value = result_future
        mock_client.send_goal_async.return_value = send_future

        axes = [0.0] * 8
        axes[4] = 1.0
        buttons = [0] * 11
        buttons[5] = 1
        node.joy_cb(_make_joy(axes=axes, buttons=buttons))
        send_future.set_result(goal_handle)

        # Press full stop (default btn_full_stop is 0 on unconfigured defaults; set explicitly)
        node.config["walking"]["btn_full_stop"] = 1
        stop_buttons = [0] * 11
        stop_buttons[1] = 1
        node.joy_cb(_make_joy(axes=axes, buttons=stop_buttons))
        goal_handle.cancel_goal_async.assert_called_once()
    finally:
        node.destroy_node()


def test_joy_node_head_mode_cycling_and_direct_control(rclpy_context):
    node, mock_client = _create_node_with_mock_client()
    try:
        assert not node.has_parameter("head")
        assert node.head_control_mode == HeadControlMode.DONT_MOVE

        node.config["head"]["gain_yaw"] = 1.0
        node.config["head"]["gain_pitch"] = -0.75
        head_mode_pub = MagicMock()
        head_pub = MagicMock()
        node.head_mode_pub = head_mode_pub
        node.head_pub = head_pub

        # Default mode publishes DONT_MOVE and does NOT publish direct head_motor_goals
        axes = [0.0] * 8
        axes[3] = 0.5  # right stick yaw
        axes[4] = 0.4  # right stick pitch
        node.joy_cb(_make_joy(axes=axes, buttons=[0] * 11))
        assert head_mode_pub.publish.call_args[0][0].head_mode == HeadMode.DONT_MOVE
        assert head_pub.publish.call_count == 0

        # Pressing D-pad right WITHOUT holding right stick click (btn 10) must not change mode
        axes_dpad_right = list(axes)
        axes_dpad_right[6] = -1.0
        node.joy_cb(_make_joy(axes=axes_dpad_right, buttons=[0] * 11))
        assert node.head_control_mode == HeadControlMode.DONT_MOVE

        # Hold right stick click (btn 10) + D-pad right -> SEARCH_FIELD_FEATURES
        mod_buttons = [0] * 11
        mod_buttons[10] = 1
        node.joy_cb(_make_joy(axes=axes_dpad_right, buttons=mod_buttons))
        assert node.head_control_mode == HeadControlMode.SEARCH_FIELD_FEATURES
        assert head_mode_pub.publish.call_args[0][0].head_mode == HeadMode.SEARCH_FIELD_FEATURES

        # Holding D-pad right across repeated messages must not advance again
        node.joy_cb(_make_joy(axes=axes_dpad_right, buttons=mod_buttons))
        assert node.head_control_mode == HeadControlMode.SEARCH_FIELD_FEATURES

        # Release D-pad, press right again -> TRACK_BALL
        node.joy_cb(_make_joy(axes=axes, buttons=mod_buttons))
        node.joy_cb(_make_joy(axes=axes_dpad_right, buttons=mod_buttons))
        assert node.head_control_mode == HeadControlMode.TRACK_BALL
        assert head_mode_pub.publish.call_args[0][0].head_mode == HeadMode.TRACK_BALL

        # Release D-pad, press right again -> DIRECT_CONTROL
        node.joy_cb(_make_joy(axes=axes, buttons=mod_buttons))
        node.joy_cb(_make_joy(axes=axes_dpad_right, buttons=mod_buttons))
        assert node.head_control_mode == HeadControlMode.DIRECT_CONTROL
        assert head_mode_pub.publish.call_args[0][0].head_mode == HeadMode.DONT_MOVE
        assert head_pub.publish.call_count == 1
        published_head_cmd = head_pub.publish.call_args[0][0]
        assert published_head_cmd.joint_names == ["head_yaw_joint", "head_pitch_joint"]
        assert published_head_cmd.positions == pytest.approx([0.5, -0.3])

        # In DIRECT_CONTROL, kick button must NOT trigger RL kick
        kick_buttons = [0] * 11
        kick_buttons[5] = 1
        node.joy_cb(_make_joy(axes=axes, buttons=kick_buttons))
        assert mock_client.send_goal_async.call_count == 0
        assert head_pub.publish.call_count == 2

        # Hold right stick click + D-pad right wraps back to DONT_MOVE
        node.joy_cb(_make_joy(axes=axes_dpad_right, buttons=mod_buttons))
        assert node.head_control_mode == HeadControlMode.DONT_MOVE
        assert head_pub.publish.call_count == 2  # no longer publishing head_motor_goals

        # Hold right stick click + D-pad left wraps backward to DIRECT_CONTROL
        axes_dpad_left = list(axes)
        axes_dpad_left[6] = 1.0
        node.joy_cb(_make_joy(axes=axes, buttons=mod_buttons))
        node.joy_cb(_make_joy(axes=axes_dpad_left, buttons=mod_buttons))
        assert node.head_control_mode == HeadControlMode.DIRECT_CONTROL

        # Switching back to TRACK_BALL via D-pad left re-enables RL kick
        node.joy_cb(_make_joy(axes=axes, buttons=mod_buttons))
        node.joy_cb(_make_joy(axes=axes_dpad_left, buttons=mod_buttons))
        assert node.head_control_mode == HeadControlMode.TRACK_BALL
        mock_client.send_goal_async.return_value = _FakeFuture()
        node.joy_cb(_make_joy(axes=axes, buttons=kick_buttons))
        assert mock_client.send_goal_async.call_count == 1
    finally:
        node.destroy_node()


def test_joy_node_animations_a_plus_dpad_and_no_say(rclpy_context):
    node, _ = _create_node_with_mock_client()
    try:
        assert not hasattr(node, "speak_pub")
        assert not hasattr(node, "send_text")

        def _finish_anim(send_future, result_future):
            goal_handle = MagicMock()
            goal_handle.accepted = True
            goal_handle.get_result_async.return_value = result_future
            send_future.set_result(goal_handle)
            wrapped = MagicMock()
            wrapped.result = PlayAnimation.Result(successful=True)
            result_future.set_result(wrapped)

        # D-pad without A must not play any animation
        axes_down = [0.0] * 8
        axes_down[7] = -1.0
        node.joy_cb(_make_joy(axes=axes_down, buttons=[0] * 11))
        assert node._anim_client.send_goal_async.call_count == 0

        # A (btn 0) + D-pad down -> "sit"
        a_buttons = [0] * 11
        a_buttons[0] = 1
        f1, r1 = _FakeFuture(), _FakeFuture()
        node._anim_client.send_goal_async.return_value = f1
        node.joy_cb(_make_joy(axes=axes_down, buttons=a_buttons))
        assert node._anim_client.send_goal_async.call_count == 1
        goal = node._anim_client.send_goal_async.call_args[0][0]
        assert isinstance(goal, PlayAnimation.Goal)
        assert goal.animation == "sit"
        assert goal.hcm is False

        # Holding A + D-pad down must not re-send
        node.joy_cb(_make_joy(axes=axes_down, buttons=a_buttons))
        assert node._anim_client.send_goal_async.call_count == 1

        # While in flight, switching to A + D-pad up is ignored
        axes_up = [0.0] * 8
        axes_up[7] = 1.0
        node.joy_cb(_make_joy(axes=axes_up, buttons=a_buttons))
        assert node._anim_client.send_goal_async.call_count == 1

        # Finish animation, release D-pad, then A + D-pad up -> "walkready"
        _finish_anim(f1, r1)
        node.joy_cb(_make_joy(axes=[0.0] * 8, buttons=a_buttons))
        f2, r2 = _FakeFuture(), _FakeFuture()
        node._anim_client.send_goal_async.return_value = f2
        node.joy_cb(_make_joy(axes=axes_up, buttons=a_buttons))
        assert node._anim_client.send_goal_async.call_count == 2
        assert node._anim_client.send_goal_async.call_args[0][0].animation == "walkready"
        _finish_anim(f2, r2)

        # A + D-pad left -> "cheering"
        axes_left = [0.0] * 8
        axes_left[6] = 1.0
        f3, r3 = _FakeFuture(), _FakeFuture()
        node._anim_client.send_goal_async.return_value = f3
        node.joy_cb(_make_joy(axes=axes_left, buttons=a_buttons))
        assert node._anim_client.send_goal_async.call_count == 3
        assert node._anim_client.send_goal_async.call_args[0][0].animation == "cheering"
        _finish_anim(f3, r3)

        # A + D-pad right -> unmapped (no animation sent)
        axes_right = [0.0] * 8
        axes_right[6] = -1.0
        node.joy_cb(_make_joy(axes=axes_right, buttons=a_buttons))
        assert node._anim_client.send_goal_async.call_count == 3

        # Unavailable server drops cleanly without locking in-flight state
        node._anim_client.server_is_ready.return_value = False
        node.joy_cb(_make_joy(axes=axes_down, buttons=a_buttons))
        assert node._anim_client.send_goal_async.call_count == 3
        assert node._anim_in_flight is False
    finally:
        node.destroy_node()


def test_joy_node_hcm_sit_combo_lb_rb_y(rclpy_context):
    node, mock_kick_client = _create_node_with_mock_client()
    try:
        # Start an active kick first so we can verify LB+RB+Y cancels it
        send_future = _FakeFuture()
        result_future = _FakeFuture()
        goal_handle = MagicMock()
        goal_handle.accepted = True
        goal_handle.get_result_async.return_value = result_future
        mock_kick_client.send_goal_async.return_value = send_future

        axes = [0.0] * 8
        axes[4] = 1.0
        kick_buttons = [0] * 11
        kick_buttons[5] = 1
        node.joy_cb(_make_joy(axes=axes, buttons=kick_buttons))
        send_future.set_result(goal_handle)
        assert mock_kick_client.send_goal_async.call_count == 1

        # Partial combo (LB + Y without RB) does not call sit
        partial_buttons = [0] * 11
        partial_buttons[4] = 1  # LB
        partial_buttons[3] = 1  # Y
        node.joy_cb(_make_joy(axes=axes, buttons=partial_buttons))
        assert node._sit_client.call_async.call_count == 0

        # Full combo LB (4) + RB (5) + Y (3) calls sit service, cancels active kick, and does not trigger a new kick
        sit_future = _FakeFuture()
        node._sit_client.call_async.return_value = sit_future
        combo_buttons = [0] * 11
        combo_buttons[4] = 1  # LB
        combo_buttons[5] = 1  # RB
        combo_buttons[3] = 1  # Y
        node.joy_cb(_make_joy(axes=axes, buttons=combo_buttons))
        assert node._sit_client.call_async.call_count == 1
        goal_handle.cancel_goal_async.assert_called_once()
        assert mock_kick_client.send_goal_async.call_count == 1

        # Holding the combo does not resend sit
        node.joy_cb(_make_joy(axes=axes, buttons=combo_buttons))
        assert node._sit_client.call_async.call_count == 1

        # Unavailable sit service drops cleanly
        node.joy_cb(_make_joy(axes=axes, buttons=[0] * 11))
        node._sit_client.service_is_ready.return_value = False
        node.joy_cb(_make_joy(axes=axes, buttons=combo_buttons))
        assert node._sit_client.call_async.call_count == 1
    finally:
        node.destroy_node()


def test_joy_node_service_modifier_suppresses_teleop_actions(rclpy_context):
    node, mock_kick_client = _create_node_with_mock_client()
    try:
        node.config["walking"]["gain_x"] = 1.0
        node.config["walking"]["stick_x"] = 1
        node.config["head"]["gain_yaw"] = 1.0
        node.config["head"]["gain_pitch"] = -0.75
        walk_pub = MagicMock()
        head_pub = MagicMock()
        head_mode_pub = MagicMock()
        node.walk_publisher = walk_pub
        node.head_pub = head_pub
        node.head_mode_pub = head_mode_pub
        mock_kick_client.send_goal_async.return_value = _FakeFuture()
        node._anim_client.send_goal_async.return_value = _FakeFuture()
        node._sit_client.call_async.return_value = _FakeFuture()

        # Start walking forward so we can verify holding Select+Start zeroes cmd_vel
        walk_axes = [0.0] * 8
        walk_axes[1] = 0.5  # forward walk
        walk_axes[3] = 0.5  # right stick yaw / kick y
        walk_axes[4] = 1.0  # right stick pitch / kick x
        walk_axes[6] = -1.0  # D-pad right
        walk_axes[7] = -1.0  # D-pad down
        node.joy_cb(_make_joy(axes=walk_axes, buttons=[0] * 11))
        assert walk_pub.publish.call_count == 1
        assert walk_pub.publish.call_args[0][0].linear.x == pytest.approx(0.5)
        head_mode_pub.publish.reset_mock()

        # Put head in DIRECT_CONTROL to also verify head_motor_goals are suppressed
        node._head_mode_index = list(HeadControlMode).index(HeadControlMode.DIRECT_CONTROL)

        # Hold Select (6) + Start (7) + RB (5) + LB (4) + Y (3) + A (0) + RS (10)
        # All motion, head, kick, animation, and HCM sit commands must be suppressed
        service_buttons = [0] * 11
        for idx in (0, 3, 4, 5, 6, 7, 10):
            service_buttons[idx] = 1
        node.joy_cb(_make_joy(axes=walk_axes, buttons=service_buttons))
        assert walk_pub.publish.call_count == 2
        stopped_twist = walk_pub.publish.call_args[0][0]
        assert stopped_twist.linear.x == pytest.approx(0.0)
        assert stopped_twist.linear.y == pytest.approx(0.0)
        assert stopped_twist.angular.z == pytest.approx(0.0)
        assert mock_kick_client.send_goal_async.call_count == 0
        assert node._anim_client.send_goal_async.call_count == 0
        assert node._sit_client.call_async.call_count == 0
        assert head_pub.publish.call_count == 0
        assert head_mode_pub.publish.call_count == 0
        assert node.head_control_mode == HeadControlMode.DIRECT_CONTROL

        # Continuing to hold service modifier does not republish walking or trigger actions
        node._head_mode_index = 0  # back to DONT_MOVE (kick normally enabled)
        node.joy_cb(_make_joy(axes=walk_axes, buttons=service_buttons))
        assert walk_pub.publish.call_count == 2
        assert mock_kick_client.send_goal_async.call_count == 0
        assert node._anim_client.send_goal_async.call_count == 0
        assert node._sit_client.call_async.call_count == 0

        # Releasing Select+Start while RB/A/sit buttons are still held must not cause a spurious rising-edge trigger
        still_held = [0] * 11
        for idx in (0, 3, 4, 5):
            still_held[idx] = 1
        node.joy_cb(_make_joy(axes=walk_axes, buttons=still_held))
        assert mock_kick_client.send_goal_async.call_count == 0
        assert node._anim_client.send_goal_async.call_count == 0
        assert node._sit_client.call_async.call_count == 0

        # After releasing RB and pressing it fresh without Select+Start, kick works again
        node.joy_cb(_make_joy(axes=walk_axes, buttons=[0] * 11))
        kick_only = [0] * 11
        kick_only[5] = 1
        node.joy_cb(_make_joy(axes=walk_axes, buttons=kick_only))
        assert mock_kick_client.send_goal_async.call_count == 1
    finally:
        node.destroy_node()


def test_controller_yaml_loads_for_all_profiles(rclpy_context):
    config_path = Path(__file__).resolve().parents[1] / "config" / "controller.yaml"
    with config_path.open() as f:
        data = yaml.safe_load(f)
    ros_params = data["/joy_to_twist"]["ros__parameters"]

    def _flatten(prefix, obj, out):
        if isinstance(obj, dict):
            for k, v in obj.items():
                _flatten(f"{prefix}.{k}" if prefix else k, v, out)
        else:
            out.append(Parameter(prefix, value=obj))

    for controller_type in ("xbox", "noname"):
        overrides = [Parameter("type", value=controller_type)]
        _flatten("", ros_params, overrides)
        node = JoyNode.__new__(JoyNode)
        # Initialize with parameter_overrides from controller.yaml
        rclpy.node.Node.__init__(node, f"joy_node_test_{controller_type}", parameter_overrides=overrides)
        try:
            # Verify all head, kick, animations, and hcm parameters exist in YAML and pass validation
            assert "misc" not in ros_params[controller_type]
            head_yaml = ros_params[controller_type]["head"]
            JoyNode._validate_head_config(head_yaml)
            assert set(head_yaml.keys()) == {
                "gain_pitch",
                "stick_pitch",
                "gain_yaw",
                "stick_yaw",
                "btn_mode_modifier",
                "axis_mode_select",
            }
            kick_yaml = ros_params[controller_type]["kick"]
            JoyNode._validate_kick_config(kick_yaml)
            assert set(kick_yaml.keys()) == {
                "btn_kick",
                "stick_x",
                "stick_y",
                "min_strength",
                "max_strength",
                "timeout",
            }
            anim_yaml = ros_params[controller_type]["animations"]
            JoyNode._validate_animations_config(anim_yaml)
            assert set(anim_yaml.keys()) == {
                "btn_modifier",
                "axis_x",
                "axis_y",
            }
            hcm_yaml = ros_params[controller_type]["hcm"]
            JoyNode._validate_hcm_config(hcm_yaml)
            assert set(hcm_yaml.keys()) == {"sit_buttons"}
            service_yaml = ros_params[controller_type]["service"]
            JoyNode._validate_service_config(service_yaml)
            assert set(service_yaml.keys()) == {"modifier_buttons"}
        finally:
            node.destroy_node()
