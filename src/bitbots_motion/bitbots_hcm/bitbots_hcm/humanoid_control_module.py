#!/usr/bin/env python3

import os
from dataclasses import dataclass, field

from bitbots_core.geometry import numpify
from bitbots_core.msgs.bitbots_msgs import ManualPenalize, RobotControlState, SetTeachingMode
from bitbots_core.msgs.builtin_interfaces import Time as TimeMsg
from bitbots_core.msgs.diagnostic_msgs import DiagnosticArray, DiagnosticStatus
from bitbots_core.msgs.sensor_msgs import Imu, JointState
from bitbots_core.msgs.std_msgs import Bool, Float32
from bitbots_core.msgs.std_srvs import Empty, SetBool
from bitbots_tts.speak import speak
from dynamic_stack_decider.dsd import DSD

from bitbots_core import Node, Time, param
from bitbots_hcm import hcm_dsd
from bitbots_hcm.hcm_dsd.hcm_blackboard import HcmBlackboard
from bitbots_hcm.type_utils import T_RobotControlState


@dataclass
class Animations:
    falling_back: str = param("falling", "Animation when falling backwards")
    falling_front: str = param("falling", "Animation when falling forwards")
    falling_left: str = param("falling", "Animation when falling to the left")
    falling_right: str = param("falling", "Animation when falling to the right")
    falling: str = param("falling", "Animation when falling")
    init: str = param("init", "Initial animation")
    stand_up_back: str = param("stand_up_back", "Stand up when lying on the back")
    stand_up_front: str = param("stand_up_front", "Stand up when lying on the front")
    startup: str = param("startup", "Startup animation")
    turning_front_left: str = param("turning_front_left", "Turn from the left side to the front")
    turning_front_right: str = param("turning_front_right", "Turn from the right side to the front")
    walk_ready: str = param("walkready", "Walk ready pose")
    sit: str = param("sit", "Sit down")


@dataclass
class Battery:
    voltage_threshold: float = param(18.0, "Voltage under which the battery is considered low")
    debounce_time: float = param(5.0, "Time the battery has to be under the threshold to be considered low (s)")


@dataclass
class HcmParams:
    simulation_active: bool = param(False, "Disables some hardware checks in simulation", read_only=True)
    visualization_active: bool = param(False, "Disables all hardware checks for visualization", read_only=True)
    pressure_sensors_installed: bool = param(False, "Whether foot pressure sensors are installed")
    imu_timeout_duration: float = param(0.5, "Time without IMU messages until an error is produced (s)")
    motor_off_time: float = param(30000000.0, "Time of no use or updates until the hcm goes to soft off")
    standing_transition_delay: float = param(
        0.2, "Seconds without significant walk motion before WALKING -> CONTROLLABLE"
    )
    motor_timeout_duration: float = param(0.5, "Time without servo messages until an error is produced (s)")
    anim_server_wait_time: float = param(10.0, "Time the hcm waits for the animation server (s)")
    animations: Animations = field(default_factory=Animations)
    stand_up_active: bool = param(True, "Enables the robot to stand up automatically")
    falling_active: bool = param(True, "Enables the check for falling and corresponding counter measures")
    falling_thresh_gyro_pitch: float = param(4.0, "Falling threshold of the pitch angular velocity")
    falling_thresh_gyro_roll: float = param(4.0, "Falling threshold of the roll angular velocity")
    falling_thresh_orient_roll: float = param(40.0, "Point of no return of the roll orientation (degrees)")
    falling_thresh_orient_pitch: float = param(40.0, "Point of no return of the pitch orientation (degrees)")
    smooth_threshold: float = param(0.04, "Duration in which the robot has to be falling to trigger the fall (s)")
    fallen_orientation_thresh: float = param(60.0, "Lean (degrees) after which the robot is considered fallen")
    fallen_angular_velocity_thresh: float = param(0.2, "Angular velocity under which the fall is considered over")
    battery: Battery = field(default_factory=Battery)


class HardwareControlManager:
    def __init__(self, node: Node):
        # The node is created by the hcm shell (bitbots_hcm.hcm), which forwards the joint goals
        self.node = node
        self.node.config = node.params(HcmParams).value

        self.node.log.debug("Starting hcm")

        # Create Dynamic Stack Decider Blackboard
        self.blackboard = HcmBlackboard(self.node)
        # Create Dynamic Stack Decider
        self.dsd = DSD(self.blackboard, "debug/dsd/hcm", node=self.node)  # type: ignore[arg-type]
        # Register actions and decisions
        self.dsd.register_actions(hcm_dsd.actions.__path__[0])
        self.dsd.register_decisions(hcm_dsd.decisions.__path__[0])
        # Load the behavior file
        self.dsd.load_behavior(os.path.join(hcm_dsd.__path__[0], "hcm.dsd"))

        # Flag to deactivate the HCM
        self.hcm_deactivated = False

        # Create subscribers
        self.node.subscribe("battery_voltage", Float32, self.voltage_cb, 1)
        self.node.subscribe("hcm_deactivate", Bool, self.deactivate_cb, 1)
        self.node.subscribe("diagnostics_agg", DiagnosticArray, self.diag_cb, 1)
        self.node.subscribe("game_controller/stop_msg", Bool, self.stop_cb, 1)

        # Create services
        # Service callbacks get a fresh response like with rclpy
        self.node.service("record_mode", SetBool, lambda req: self.set_record_mode_callback(req, SetBool.Response()))
        self.node.service(
            "play_animation_mode", SetBool, lambda req: self.set_animation_mode_callback(req, SetBool.Response())
        )
        self.teaching_mode_service = self.node.service(
            "teaching_mode",
            SetTeachingMode,
            lambda req: self.set_teaching_mode_callback(req, SetTeachingMode.Response()),
        )
        self.manual_penalize_service = self.node.service(
            "manual_penalize",
            ManualPenalize,
            lambda req: self.set_manual_penalize_mode_callback(req, ManualPenalize.Response()),
        )
        self.sit_service = self.node.service("sit", Empty, lambda req: self.sit_callback(req, Empty.Response()))

        # Store time of the last tick
        self.last_tick_start_time = self.node.now()

        # Announce the HCM startup
        speak("Starting HCM", self.blackboard.speak_publisher, priority=50)

    def tick(self):
        """
        Keeps updating the DSD and publishes its current state.
        All the forwarding of joint goals is directly done in the callbacks to reduce latency.
        """
        # Store the time of the current tick
        tick_start_time = self.node.now()
        # This can happen in simulation due to bad implementation in rclpy
        if self.last_tick_start_time != tick_start_time:
            self.last_tick_start_time = tick_start_time
            # Do not perform any behavior if the HCM is deactivated
            if self.hcm_deactivated:
                self.blackboard.current_state = RobotControlState.CONTROLLABLE
            else:
                try:
                    # Step the dsd
                    self.dsd.update()
                except IndexError:
                    # this error will happen during shutdown procedure, just ignore it
                    pass

    def deactivate_cb(self, msg: Bool):
        """Deactivates the HCM."""
        self.hcm_deactivated = msg.data

    def stop_cb(self, msg: Bool):
        self.blackboard.game_controller_stop = msg.data

    def set_manual_penalize_mode_callback(self, req: ManualPenalize.Request, resp: ManualPenalize.Response):
        """Callback for the manual penalize service."""
        if req.penalize == ManualPenalize.Request.OFF:
            self.blackboard.stopped = False
        elif req.penalize == ManualPenalize.Request.ON:
            self.blackboard.stopped = True
        elif req.penalize == ManualPenalize.Request.SWITCH:
            self.blackboard.stopped = not self.blackboard.stopped
        else:
            self.node.log.error("Manual penalize call with unspecified request")
            resp.success = False
            return resp
        resp.success = True
        return resp

    def voltage_cb(self, msg: Float32):
        """Receives data sent by the battery management system."""
        self.blackboard.battery_voltage = msg.data

    def diag_cb(self, msg: DiagnosticArray):
        """Updates the diagnostic state."""
        status: DiagnosticStatus
        for status in msg.status:
            if "/Servos/" in status.name:
                if status.level == DiagnosticStatus.ERROR:
                    if "Overload" in status.message:
                        self.blackboard.servo_overload = True
                    elif "Overheat" in status.message:
                        self.blackboard.servo_overheat = True

            elif "/Servos" in status.name:
                self.blackboard.servo_diag_error = status.level in (DiagnosticStatus.ERROR, DiagnosticStatus.STALE)
            elif "/IMU" in status.name:
                self.blackboard.imu_diag_error = status.level in (DiagnosticStatus.ERROR, DiagnosticStatus.STALE)

    def get_state(self) -> T_RobotControlState:
        """Returns the current state of the HCM."""
        return self.blackboard.current_state

    def sit_callback(self, req: Empty.Request, resp: Empty.Response):
        """Sits the robot down and turns of the motors. (non-reversable)"""
        self.blackboard.sitting = True
        self.node.log.warn(f"Received sit request. {self.blackboard.sitting=}")
        return resp

    def set_animation_mode_callback(self, request: SetBool.Request, response: SetBool.Response):
        # Check if the robot is in a state where it is allowed to play animations
        if request.data:  # We want to go into the animation mode
            if self.blackboard.current_state in [RobotControlState.CONTROLLABLE, RobotControlState.RECORD]:
                self.blackboard.last_animation_start_time = self.node.now()
                self.blackboard.external_animation_running = True
                response.success = True
                response.message = "Robot is now in animation mode, have fun!"
                return response
            else:
                response.success = False
                response.message = "Robot is not in a state where it is allowed to play new animations"
                return response
        else:  # We want to go out of the animation mode
            if self.blackboard.current_state in [RobotControlState.ANIMATION_RUNNING, RobotControlState.RECORD]:
                self.blackboard.external_animation_running = False
                response.success = True
                response.message = "Animation stopped successfully"
                return response
            else:
                response.success = False
                response.message = "Robot is not in a state where it is allowed to stop animations"
                return response

    def set_record_mode_callback(self, request: SetBool.Request, response: SetBool.Response):
        self.blackboard.record_active = request.data
        response.success = True
        return response

    def set_teaching_mode_callback(
        self, request: SetTeachingMode.Request, response: SetTeachingMode.Response
    ) -> SetTeachingMode.Response:
        # Store modifiable version of the requested state.
        state = request.state

        # Modify requested state if request state is SWITCH so that it switches between HOLD and TEACH after it was turned on once.
        if state == SetTeachingMode.Request.SWITCH:
            if self.blackboard.teaching_mode_state in [SetTeachingMode.Request.HOLD, SetTeachingMode.Request.OFF]:
                state = SetTeachingMode.Request.TEACH
            elif self.blackboard.teaching_mode_state == SetTeachingMode.Request.TEACH:
                state = SetTeachingMode.Request.HOLD

        # Check if we are able to start the teaching mode
        if state == SetTeachingMode.Request.TEACH and self.blackboard.current_state not in [
            RobotControlState.CONTROLLABLE,
            RobotControlState.PICKED_UP,
            RobotControlState.PENALTY,
            RobotControlState.RECORD,
        ]:
            # Respond that we can not activate the teaching mode in the current state
            response.success = False
            return response

        if (
            state == SetTeachingMode.Request.HOLD
            and self.blackboard.teaching_mode_state != SetTeachingMode.Request.TEACH
        ):
            response.success = False
            return response

        # Activate / Deactivate teaching mode
        self.blackboard.teaching_mode_state = state
        response.success = True
        return response

    # The following methods are used to set the blackboard values from the hcm shell (bitbots_hcm.hcm)
    def set_last_animation_goal_time(self, time_msg: TimeMsg):
        self.blackboard.last_animation_goal_time = Time.from_msg(time_msg)

    def set_last_walking_goal_time(self, time_msg: TimeMsg):
        self.blackboard.last_walking_goal_time = Time.from_msg(time_msg)

    def set_last_significant_walk_motion_time(self, time_msg: TimeMsg):
        self.blackboard.last_significant_walk_motion_time = Time.from_msg(time_msg)

    def set_last_kick_goal_time(self, time_msg: TimeMsg):
        self.blackboard.last_kick_goal_time = Time.from_msg(time_msg)

    def set_current_joint_state(self, joint_state_msg: JointState):
        self.blackboard.previous_joint_state = self.blackboard.current_joint_state
        self.blackboard.current_joint_state = joint_state_msg

    def set_imu(self, msg: Imu):
        self.blackboard.previous_imu_msg = self.blackboard.imu_msg
        self.blackboard.accel = numpify(msg.linear_acceleration)
        self.blackboard.gyro = numpify(msg.angular_velocity)
        self.blackboard.quaternion = numpify(msg.orientation)

        self.blackboard.smooth_gyro = 0.95 * self.blackboard.smooth_gyro + 0.05 * self.blackboard.gyro
        self.blackboard.smooth_accel = 0.99 * self.blackboard.smooth_accel + 0.01 * self.blackboard.accel
        self.blackboard.not_much_smoothed_gyro = (
            0.5 * self.blackboard.not_much_smoothed_gyro + 0.5 * self.blackboard.gyro
        )

        self.blackboard.imu_msg = msg
