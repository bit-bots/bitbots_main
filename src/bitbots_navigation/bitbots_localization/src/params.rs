//! Parameters of the localization (see `config/config.yaml` for the values used on the robots).

use bitbots_core::Params;

#[derive(Params, Clone, Debug)]
pub struct Config {
    pub misc: Misc,
    pub ros: Ros,
    pub particle_filter: ParticleFilterConfig,
}

#[derive(Params, Clone, Debug)]
pub struct Misc {
    /// Initialization mode for the filters particle distribution
    #[param(default = 0, min = 0, max = 4)]
    pub init_mode: i32,
    /// Percentage of particles which are considered to be the best ones. These particles are used to calculate the pose estimate
    #[param(default = 100, min = 0, max = 100)]
    pub percentage_best_particles: i32,
    /// Maximum linear motion (m/s) which is considered to be a movement. Updates larger than this are deemed unrealistic and are ignored
    #[param(default = 3.0, min = 0.0)]
    pub max_motion_linear: f64,
    /// Maximum angular motion (rad/s) which is considered to be a movement. Updates larger than this are deemed unrealistic and are ignored
    #[param(default = 8.0, min = 0.0)]
    pub max_motion_angular: f64,
}

#[derive(Params, Clone, Debug)]
pub struct Ros {
    /// Topic for the line pointcloud input messages
    #[param(default = "line_mask_relative_pc", read_only)]
    pub line_pointcloud_topic: String,
    /// Topic for the goal input messages
    #[param(default = "goals_simulated", read_only)]
    pub goal_topic: String,
    /// Topic for the particle publishing messages
    #[param(default = "pose_particles", read_only)]
    pub particle_publishing_topic: String,
    /// Activate debug visualization
    #[param(default = true)]
    pub debug_visualization: bool,
    /// The odometry frame name
    #[param(default = "odom", read_only)]
    pub odom_frame: String,
    /// The base footprint frame name
    #[param(default = "base_footprint", read_only)]
    pub base_footprint_frame: String,
    /// The map frame name
    #[param(default = "map", read_only)]
    pub map_frame: String,
    /// The frame which is used for publishing the pose estimate
    #[param(default = "localization_raw", read_only)]
    pub publishing_frame: String,
}

#[derive(Params, Clone, Debug)]
pub struct ParticleFilterConfig {
    /// Number of particles
    #[param(default = 300, min = 1, max = 10000, read_only)]
    pub particle_number: i32,
    /// Frequency at which the filter is updated
    #[param(default = 10, min = 1, max = 200, read_only)]
    pub rate: i32,
    /// Number of steps after which resampling is performed
    #[param(default = 2, min = 1)]
    pub resampling_interval: i32,
    pub diffusion: Diffusion,
    pub drift: Drift,
    pub weighting: Weighting,
    pub scoring: Scoring,
    pub confidences: Confidences,
}

#[derive(Params, Clone, Debug)]
pub struct Diffusion {
    /// Standard deviation for the diffusion in x direction
    #[param(default = 0.8, min = 0.0)]
    pub x_std_dev: f64,
    /// Standard deviation for the diffusion in y direction
    #[param(default = 0.8, min = 0.0)]
    pub y_std_dev: f64,
    /// Standard deviation for the diffusion in theta (rotation) direction
    #[param(default = 0.9, min = 0.0)]
    pub t_std_dev: f64,
    /// Scaling multiplier for the diffusion (hacky way to change the diffusion strength)
    #[param(default = 0.001, min = 0.0)]
    pub multiplier: f64,
    /// Starting diffusion multiplier value. This can be used to increase the diffusion shortly after initialization, which can help with initial exploration and convergence
    #[param(default = 0.05, min = 0.0)]
    pub starting_multiplier: f64,
    /// Number of filter steps in which the value of the starting_multiplier is used.
    #[param(default = 40, min = 0)]
    pub starting_steps_with_higher_diffusion: i32,
}

#[derive(Params, Clone, Debug)]
pub struct Drift {
    /// Relationship between the moved distance and the noise which is added to the direction of movement (!= rotation as our robot is holonomic)
    #[param(default = 0.3, min = 0.0)]
    pub distance_to_direction: f64,
    /// Relationship between the rotational movement of the robot and the noise which is added to its direction of movement estimates
    #[param(default = 0.0, min = 0.0)]
    pub rotation_to_direction: f64,
    /// Relationship between the moved distance and the noise which is added to the distance estimates
    #[param(default = 0.05, min = 0.0)]
    pub distance_to_distance: f64,
    /// Relationship between the rotational movement of the robot and the noise which is added to the distance estimates
    #[param(default = 0.2, min = 0.0)]
    pub rotation_to_distance: f64,
    /// Relationship between the moved distance and the noise which is added to the rotation estimates
    #[param(default = 0.05, min = 0.0)]
    pub distance_to_rotation: f64,
    /// Relationship between the rotational movement of the robot and the noise which is added to the rotation estimates
    #[param(default = 0.2, min = 0.0)]
    pub rotation_to_rotation: f64,
    /// Maximum rotation which is expected for a single step
    #[param(default = 0.99, min = 0.0)]
    pub max_rotation: f64,
    /// Maximum translation which is expected for a single step
    #[param(default = 0.99, min = 0.0)]
    pub max_translation: f64,
}

#[derive(Params, Clone, Debug)]
pub struct Weighting {
    /// Minimum possible weight for a particle. Values below this value are clamped to this value
    #[param(default = 0.01, min = 0.0, max = 1.0)]
    pub min_weight: f64,
    /// Weight which is set for a particle after resampling
    #[param(default = 0.01, min = 0.0, max = 1.0)]
    pub particle_reset_weight: f64,
    /// Weight decrease for particles which are out of the field
    #[param(default = 0.01, min = 0.0, max = 1.0)]
    pub out_of_field_weight_decrease: f64,
    /// Distance (m) from the field border in which particles are considered to be out of the field
    #[param(default = 0.5, min = -5.0, max = 5.0)]
    pub out_of_field_range: f64,
}

#[derive(Params, Clone, Debug)]
pub struct ScoringClass {
    /// Weighing how much the information of this class is considered for the scoring of a particle
    #[param(default = 0.0, min = 0.0, max = 1.0)]
    pub factor: f64,
    /// Score which is given to a measurement (e.g. projected line pixel) if it is out of the field
    #[param(default = 0.0, min = 0.0, max = 100.0)]
    pub out_of_field_score: f64,
}

#[derive(Params, Clone, Debug)]
pub struct Scoring {
    pub lines: ScoringClass,
    pub goal: ScoringClass,
}

#[derive(Params, Clone, Debug)]
pub struct Confidences {
    /// Confidence we have in each data point of the line information. Meaning each projected line pixel
    #[param(default = 0.01, min = 0.0, max = 1.0)]
    pub line_element: f64,
    /// Confidence we have in each data point of the goal information. Meaning each projected goal post
    #[param(default = 0.0, min = 0.0, max = 1.0)]
    pub goal_element: f64,
}
