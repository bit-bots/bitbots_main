
import numpy
from bitbots_core.msgs.bitbots_msgs import TTS, JointTorque, PlayAnimation, RobotControlState, SetTeachingMode
from bitbots_core.msgs.geometry_msgs import Twist
from bitbots_core.msgs.livelybot_msg import PowerSwitch
from bitbots_core.msgs.sensor_msgs import Imu, JointState
from bitbots_core.msgs.std_msgs import Empty as EmptyMsg

from bitbots_core import ActionClient, Future, Node, Time
from bitbots_hcm.type_utils import T_RobotControlState


class HcmBlackboard:
    def __init__(self, node: Node):
        self.node = node

        # Basic state
        self.current_state: T_RobotControlState = RobotControlState.STARTUP
        self.stopped: bool = False
        self.game_controller_stop: bool = False

        # Save start time
        self.start_time: Time = self.node.now()

        # Get parameters
        self.simulation_active: bool = self.node.config.simulation_active
        self.visualization_active: bool = self.node.config.visualization_active

        # Create service clients
        self.motor_switch_pub = self.node.publisher("/power_switch_control", PowerSwitch, 10)

        # Create action clients and corresponding goal handles
        self.animation_action_client: ActionClient = self.node.action_client("animation", PlayAnimation)
        self.animation_action_current_goal: Future | None = None

        # Create publishers
        self.walk_pub = self.node.publisher("cmd_vel", Twist, 1)
        self.cancel_path_planning_pub = self.node.publisher("pathfinding/cancel", EmptyMsg, 1)
        self.speak_publisher = self.node.publisher("speak", TTS, 1)
        self.torque_publisher = self.node.publisher("set_torque_individual", JointTorque, 10)

        # Latest imu data
        self.accel = numpy.array([0, 0, 0])
        self.gyro = numpy.array([0, 0, 0])
        self.smooth_accel = numpy.array([0, 0, 0])
        self.smooth_gyro = numpy.array([0, 0, 0])
        self.not_much_smoothed_gyro = numpy.array([0, 0, 0])
        self.quaternion = numpy.array([0, 0, 0, 1.0])

        # Animation
        # Animation states
        self.external_animation_running: bool = False
        self.last_animation_goal_time: Time | None = None
        self.last_animation_start_time: Time | None = None
        self.record_active: bool = False

        # Get animation parameters
        self.animation_name_falling_back: str = self.node.config.animations.falling_back
        self.animation_name_falling_front: str = self.node.config.animations.falling_front
        self.animation_name_falling_left: str = self.node.config.animations.falling_left
        self.animation_name_falling_right: str = self.node.config.animations.falling_right
        self.animation_name_falling: str = self.node.config.animations.falling
        self.animation_name_init: str = self.node.config.animations.init
        self.animation_name_stand_up_back: str = self.node.config.animations.stand_up_back
        self.animation_name_stand_up_front: str = self.node.config.animations.stand_up_front
        self.animation_name_startup: str = self.node.config.animations.startup
        self.animation_name_sit: str = self.node.config.animations.sit
        self.animation_name_walk_ready: str = self.node.config.animations.walk_ready
        self.animation_name_turning_front_left: str = self.node.config.animations.turning_front_left
        self.animation_name_turning_front_right: str = self.node.config.animations.turning_front_right

        # Teaching State
        self.teaching_mode_state: int = SetTeachingMode.Request.OFF

        # Sitting
        self.sitting = False

        # Motor State
        self.current_joint_state: JointState | None = None
        self.previous_joint_state: JointState | None = None
        self.last_different_joint_state_time: Time | None = None
        self.is_power_on: bool = True  # TODO: This never gets updated, but read in check_hardware decision

        # Motor Parameters
        self.motor_timeout_duration: float = self.node.config.motor_timeout_duration
        self.motor_off_time: float = self.node.config.motor_off_time
        self.imu_timeout_duration: float = self.node.config.imu_timeout_duration

        # Walking state
        self.last_walking_goal_time: Time | None = None
        # Time of the last walk motor goal that deviated significantly
        self.last_significant_walk_motion_time: Time | None = None
        # Seconds without significant walk motion before dropping from WALKING to CONTROLLABLE
        self.standing_transition_delay: float = self.node.config.standing_transition_delay

        # Falling
        # Parameters
        self.is_stand_up_active = self.node.config.stand_up_active
        self.falling_detection_active = self.node.config.falling_active
        self.in_squat: bool = False  # Needed for sequencing of the stand up motion

        # Kicking
        # State
        self.last_kick_goal_time: Time | None = None

        # IMU state
        self.imu_msg: Imu | None = None
        self.previous_imu_msg: Imu | None = None
        self.last_different_imu_state_time: Time | None = None

        # Battery state
        self.battery_voltage_threshold: float = self.node.config.battery.voltage_threshold
        self.battery_debounce_time: float = self.node.config.battery.debounce_time
        self.battery_voltage: float | None = None

        # Diagnostics state
        self.servo_diag_error: bool = False
        self.servo_overload: bool = False
        self.servo_overheat: bool = False
        self.imu_diag_error: bool = False
        self.pressure_diag_error: bool = False

    def cancel_path_planning(self):
        self.cancel_path_planning_pub.publish(EmptyMsg())
