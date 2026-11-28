"""Parameters (converted from the generate_parameter_library definition of `bitbots_path_planning`)."""

from dataclasses import dataclass, field

from bitbots_core import param


@dataclass
class MapInflation:
    robot_radius: float = param(
        0.3,
        "Radius of a circle on the ground that represents the space occupied by our robot. Instead of planning with both a robot polygon/circle and an obstacle polygon, we just inflate the obstacles and assume the robot is a point. This is faster and simpler.",
    )
    obstacle_margin: float = param(
        0.1,
        "Distance we want to keep to obstacles when planning a path around them. No immediate action is required if the robot is closer than this distance to an obstacle, but we don't consider paths this close during the visibility graph generation.",
    )


@dataclass
class MapGoalObstacle:
    width: float = param(
        0.1,
        "Width of the goal frame obstacle walls. Like all obstacles they are additionally inflated by the robot radius during planning.",
    )
    back_extension: float = param(
        0.5,
        "How far the back wall of the goal obstacle is extended away from the field, so we do not plan paths through the narrow space behind the goal.",
    )


@dataclass
class Map:
    planning_frame: str = param("map", "The frame in which the path planning is done")
    ball_update_topic: str = param(
        "ball_position_relative_filtered", "The topic to subscribe to for ball detections", read_only=True
    )
    robot_update_topic: str = param(
        "robots_relative_filtered", "The topic to subscribe to for robot detections", read_only=True
    )
    ball_diameter: float = param(0.13, "The diameter of the ball", read_only=True)
    inflation: MapInflation = field(default_factory=MapInflation)
    goal_obstacle: MapGoalObstacle = field(default_factory=MapGoalObstacle)


@dataclass
class Controller:
    carrot_distance: int = param(1, "The distance to the carrot that we want to reach on the path", min=0, max=100)
    max_rotation_vel: float = param(
        1.0, "The maximum rotation velocity of the robot in rad/s around the z-axis", min=0.0, max=1.21
    )
    max_vel_x: float = param(
        1.0,
        "Maximum velocity we want to reach in different directions (base_footprint coordinate system)",
        min=0.0,
        max=2.0,
    )
    min_vel_x: float = param(
        -0.9,
        "Minimum velocity we want to reach in different directions (base_footprint coordinate system)",
        min=-1.0,
        max=0.0,
    )
    max_vel_y: float = param(
        0.3,
        "Maximum velocity we want to reach in different directions (base_footprint coordinate system)",
        min=0.0,
        max=1.0,
    )
    smoothing_tau: float = param(
        0.04,
        "This is the time constant of the exponential smoothing filter. The higher the value, the more smoothing is applied. It denotes the time after which a unit step function input signal reaches 63% (1-1/e) of its original strength. In other words, it denotes the time it takes for a new input to be 63% integrated into the output. It is update rate independent!",
        min=0.0,
        max=1.0,
    )
    rotation_i_factor: float = param(
        0.0, "Integral gain to counter constant disturbances (not really tested/used)", min=0.0, max=1.0
    )
    rotation_slow_down_factor: float = param(3.0, "Clamped p gain of the rotation controller", min=0.0, max=4.0)
    translation_slow_down_factor: float = param(1.5, "Clamped p gain of the translation controller", min=0.0, max=4.0)
    orient_to_goal_distance: float = param(
        0.3,
        "Distance at which we switch from orienting towards the path to orienting towards the goal poses orientation (in meters)",
        min=0.0,
        max=10.0,
    )


@dataclass
class Params:
    base_footprint_frame: str = param("base_footprint", "The frame of the robot base", read_only=True)
    tf_buffer_duration: float = param(5.0, "-", min=0.0, max=10.0)
    rate: float = param(20.0, "The rate at which the path planning is executed", min=0.0, max=100.0)
    map: Map = field(default_factory=Map)
    controller: Controller = field(default_factory=Controller)
