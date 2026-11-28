"""Parameters (converted from the generate_parameter_library definition of `bitbots_ball_filter`)."""

from dataclasses import dataclass, field

from bitbots_core import param


@dataclass
class Ros:
    camera_info_subscribe_topic: str = param(
        "/zed/zed_node/rgb/camera_info", "Topic of the camera info", read_only=True
    )
    ball_subscribe_topic: str = param("balls_relative", "Topic to subscribe to for ball detections", read_only=True)
    ball_position_publish_topic: str = param(
        "ball_position_relative_filtered", "Topic to publish the filtered ball position", read_only=True
    )
    ball_filter_reset_service_name: str = param("ball_filter_reset", "Service to reset the ball filter", read_only=True)


@dataclass
class FilterCovarianceNegativeObservation:
    value: float = param(
        1.5,
        "Value by which the covariance is increased if we have a negative observation, meaning we did not see the ball if we should have seen it.",
        min=0.0,
        max=10.0,
    )
    ignore_border: float = param(
        0.1,
        "Border as a fraction of the image height and width. We do not consider the negative observation if they are close to the border of the image, as we might not see the ball there, when it is partially occluded.",
        min=0.0,
        max=1.0,
    )


@dataclass
class FilterCovariance:
    process_noise: float = param(
        0.002, "Noise which is added to the estimated position without new measurements", min=0.0, max=1.0
    )
    measurement_uncertainty: float = param(0.5, "Ball measurement certainty in filter", min=0.0, max=1.0)
    distance_factor: float = param(
        0.02,
        "Factor to increase the noise if the ball measurement is further away. This also depends on the reference distance.",
        min=0.0,
        max=1.0,
    )
    negative_observation: FilterCovarianceNegativeObservation = field(
        default_factory=FilterCovarianceNegativeObservation
    )


@dataclass
class FilterTracking:
    ignore_measurement_threshold: float = param(
        6.0,
        "We calculate a distance around our filter state over which we ignore measurements. This threshold is based on the covariance of the filter scaled by this factor. This is used to ignore false positives if we already have a good estimation.",
        min=0.0,
        max=10.0,
    )


@dataclass
class Filter:
    frame: str = param("odom", "Frame to filter the ball in", choices=["map", "odom"], read_only=True)
    rate: int = param(62, "Filtering rate in Hz", min=0, max=100, read_only=True)
    covariance: FilterCovariance = field(default_factory=FilterCovariance)
    tracking: FilterTracking = field(default_factory=FilterTracking)


@dataclass
class Params:
    ros: Ros = field(default_factory=Ros)
    filter: Filter = field(default_factory=Filter)
