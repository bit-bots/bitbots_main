//! Robot state, motion model, observation model and initial distributions of the localization.

use std::{f64::consts::PI, sync::Arc};

use bitbots_core::geometry::{Iso3, iso_2d, iso_yaw};
use nalgebra::Matrix3x2;
use rand::Rng;
use rand_distr::{Distribution, Normal};

use crate::{
    filter::{MovementModel, ObservationModel, Particle, ParticleFilter, State, StateDistribution},
    map::Map,
    params::Config,
};

pub fn signed_angle(mut angle: f64) -> f64 {
    if angle > PI {
        angle -= PI * 2.0;
    }
    if angle < -PI {
        angle += PI * 2.0;
    }
    angle
}

/// (angle, radius)
pub fn cartesian_to_polar(x: f64, y: f64) -> (f64, f64) {
    (y.atan2(x), x.hypot(y))
}

pub fn polar_to_cartesian(angle: f64, radius: f64) -> (f64, f64) {
    (radius * angle.cos(), radius * angle.sin())
}

/// Gaussian sample with the given standard deviation (sign is ignored)
#[inline]
fn gaussian<R: Rng>(rng: &mut R, std_dev: f64) -> f64 {
    let std_dev = std_dev.abs();
    if std_dev == 0.0 {
        return 0.0;
    }
    Normal::new(0.0, std_dev).map_or(0.0, |n| n.sample(rng))
}

#[inline]
fn uniform<R: Rng>(rng: &mut R, min: f64, max: f64) -> f64 {
    // Like the original generator, `min > max` is allowed
    rng.random::<f64>() * (max - min) + min
}

/// Pose of the robot on the field. The orientation is stored as sine/cosine so that weighted means work.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotState {
    pub x: f64,
    pub y: f64,
    pub sin_theta: f64,
    pub cos_theta: f64,
}

impl Default for RobotState {
    fn default() -> Self {
        Self { x: 0.0, y: 0.0, sin_theta: 0.0, cos_theta: 1.0 }
    }
}

impl RobotState {
    pub fn new(x: f64, y: f64, theta: f64) -> Self {
        let mut s = Self { x, y, ..Default::default() };
        s.set_theta(theta);
        s
    }

    pub fn from_iso(iso: &Iso3) -> Self {
        Self::new(iso.translation.x, iso.translation.y, iso_yaw(iso))
    }

    pub fn theta(&self) -> f64 {
        self.sin_theta.atan2(self.cos_theta)
    }

    pub fn set_theta(&mut self, theta: f64) {
        let t = signed_angle(theta);
        self.sin_theta = t.sin();
        self.cos_theta = t.cos();
    }

    pub fn iso(&self) -> Iso3 {
        iso_2d(self.x, self.y, self.theta())
    }
}

impl State for RobotState {
    fn scaled(&self, factor: f64) -> Self {
        Self {
            x: self.x * factor,
            y: self.y * factor,
            sin_theta: self.sin_theta * factor,
            cos_theta: self.cos_theta * factor,
        }
    }

    fn accumulate(&mut self, other: &Self) {
        self.x += other.x;
        self.y += other.y;
        self.sin_theta += other.sin_theta;
        self.cos_theta += other.cos_theta;
    }
}

/// Odometry movement since the last filter step (in the robot frame)
#[derive(Clone, Copy, Debug, Default)]
pub struct Motion {
    pub linear_x: f64,
    pub linear_y: f64,
    pub angular_z: f64,
}

pub struct RobotMotionModel {
    pub diffuse_multiplier: f64,
    x_std_dev: f64,
    y_std_dev: f64,
    t_std_dev: f64,
    /// Rows: direction, distance, rotation. Columns: distance, rotation
    drift_cov: Matrix3x2<f64>,
}

impl RobotMotionModel {
    pub fn new(config: &Config) -> Self {
        let pf = &config.particle_filter;
        let d = &pf.drift;
        let rate = f64::from(pf.rate);
        let mut drift_cov = Matrix3x2::new(
            d.distance_to_direction,
            d.rotation_to_direction,
            d.distance_to_distance,
            d.rotation_to_distance,
            d.distance_to_rotation,
            d.rotation_to_rotation,
        );
        // Scale drift from drift per second to drift per filter iteration
        drift_cov /= rate;
        let col0 = drift_cov.column(0) * (1.0 / (d.max_translation / rate));
        let col1 = drift_cov.column(1) * (1.0 / (d.max_rotation / rate));
        drift_cov.set_column(0, &col0);
        drift_cov.set_column(1, &col1);
        Self {
            diffuse_multiplier: pf.diffusion.starting_multiplier,
            x_std_dev: pf.diffusion.x_std_dev,
            y_std_dev: pf.diffusion.y_std_dev,
            t_std_dev: pf.diffusion.t_std_dev,
            drift_cov,
        }
    }
}

impl MovementModel<RobotState> for RobotMotionModel {
    type Motion = Motion;

    fn drift<R: Rng>(&self, state: &mut RobotState, motion: &Motion, rng: &mut R) {
        let (angle, radius) = cartesian_to_polar(motion.linear_x, motion.linear_y);
        let orientation = signed_angle(motion.angular_z);
        let c = &self.drift_cov;
        let rot_with_drift = angle - gaussian(rng, c[(0, 0)] * radius + c[(0, 1)] * orientation.abs());
        let dist_with_drift = radius - gaussian(rng, c[(1, 0)] * radius + c[(1, 1)] * orientation.abs());
        let orientation_with_drift = orientation - gaussian(rng, c[(2, 0)] * radius + c[(2, 1)] * orientation.abs());
        let (dx, dy) = polar_to_cartesian(state.theta() + rot_with_drift, dist_with_drift);
        state.x += dx;
        state.y += dy;
        let theta = state.theta() + orientation_with_drift;
        state.set_theta(theta);
    }

    fn diffuse<R: Rng>(&self, state: &mut RobotState, rng: &mut R) {
        state.x += gaussian(rng, self.x_std_dev) * self.diffuse_multiplier;
        state.y += gaussian(rng, self.y_std_dev) * self.diffuse_multiplier;
        let theta = state.theta() + gaussian(rng, self.t_std_dev) * self.diffuse_multiplier;
        state.set_theta(theta);
    }
}

/// Field dimensions from the global blackboard
#[derive(Clone, Copy, Debug, Default)]
pub struct FieldDimensions {
    pub x: f64,
    pub y: f64,
    pub padding: f64,
}

/// Measurement in polar coordinates relative to the robot: (angle, radius)
pub type Polar = (f64, f64);

pub struct RobotPoseObservationModel {
    pub lines: Option<Arc<Map>>,
    pub goals: Option<Arc<Map>>,
    pub config: Arc<Config>,
    pub field: FieldDimensions,
    pub measurement_lines: Vec<Polar>,
    pub measurement_goals: Vec<Polar>,
    /// Inverse of the odometry movement since the measurements were taken
    pub movement_since_lines_inv: Iso3,
    pub movement_since_goals_inv: Iso3,
}

impl RobotPoseObservationModel {
    pub fn new(lines: Option<Arc<Map>>, goals: Option<Arc<Map>>, config: Arc<Config>, field: FieldDimensions) -> Self {
        Self {
            lines,
            goals,
            config,
            field,
            measurement_lines: Vec::new(),
            measurement_goals: Vec::new(),
            movement_since_lines_inv: Iso3::identity(),
            movement_since_goals_inv: Iso3::identity(),
        }
    }

    fn weight_for_class(state: &RobotState, measurement: &[Polar], map: Option<&Map>, movement_inv: &Iso3) -> f64 {
        let Some(map) = map else { return 0.0 };
        if measurement.is_empty() {
            return 0.0;
        }
        let at_measurement = RobotState::from_iso(&(state.iso() * movement_inv));
        let theta = at_measurement.theta();
        let sum: f64 = measurement.iter().map(|obs| map.rating(at_measurement.x, at_measurement.y, theta, *obs)).sum();
        (sum / measurement.len() as f64).powi(2)
    }

    pub fn clear_measurement(&mut self) {
        self.measurement_lines.clear();
        self.measurement_goals.clear();
    }
}

impl ObservationModel<RobotState> for RobotPoseObservationModel {
    fn measure(&self, state: &RobotState) -> f64 {
        let lines = Self::weight_for_class(
            state,
            &self.measurement_lines,
            self.lines.as_deref(),
            &self.movement_since_lines_inv,
        );
        let goals = Self::weight_for_class(
            state,
            &self.measurement_goals,
            self.goals.as_deref(),
            &self.movement_since_goals_inv,
        );
        let pf = &self.config.particle_filter;
        let scoring = &pf.scoring;
        let mut weight = ((1.0 - scoring.lines.factor) + scoring.lines.factor * lines)
            * ((1.0 - scoring.goal.factor) + scoring.goal.factor * goals);
        if weight < pf.weighting.min_weight {
            weight = pf.weighting.min_weight;
        }
        // The original uses a float for the range
        let range = f64::from(pf.weighting.out_of_field_range as f32);
        let half_x = (self.field.x + self.field.padding) / 2.0 + range;
        let half_y = (self.field.y + self.field.padding) / 2.0 + range;
        if state.x > half_x || state.x < -half_x || state.y > half_y || state.y < -half_y {
            weight -= pf.weighting.out_of_field_weight_decrease;
        }
        weight
    }

    fn measurements_available(&self) -> bool {
        !self.measurement_lines.is_empty() || !self.measurement_goals.is_empty()
    }

    fn min_weight(&self) -> f64 {
        self.config.particle_filter.weighting.min_weight
    }
}

/// Distributions for the initialization (`init_mode` of the reset service)
pub enum InitDistribution {
    OwnSideline { field_x: f64, field_y: f64 },
    OpponentHalf { min_x: f64, min_y: f64, max_x: f64, max_y: f64 },
    OwnHalf { min_x: f64, min_y: f64, max_x: f64, max_y: f64 },
    Position { x: f64, y: f64 },
    Pose { x: f64, y: f64, theta: f64 },
}

impl InitDistribution {
    pub fn own_sideline(field: &FieldDimensions) -> Self {
        Self::OwnSideline { field_x: field.x, field_y: field.y }
    }

    pub fn opponent_half(field: &FieldDimensions) -> Self {
        Self::OpponentHalf {
            min_x: field.x / 2.0 + 0.5,
            min_y: -field.y / 2.0 - 0.5,
            max_x: -0.5,
            max_y: field.y / 2.0 + 0.5,
        }
    }

    pub fn own_half(field: &FieldDimensions) -> Self {
        Self::OwnHalf { min_x: -field.x / 2.0, min_y: -field.y / 2.0, max_x: 0.0, max_y: field.y / 2.0 }
    }
}

impl StateDistribution<RobotState> for InitDistribution {
    fn draw<R: Rng>(&self, rng: &mut R) -> RobotState {
        match *self {
            Self::OwnSideline { field_x, field_y } => {
                if uniform(rng, 0.0, 1.0) > 0.5 {
                    RobotState::new(
                        uniform(rng, -field_x / 2.0, 0.0),
                        gaussian(rng, 0.1) - field_y / 2.0,
                        gaussian(rng, 0.2) + 1.57,
                    )
                } else {
                    RobotState::new(
                        uniform(rng, -field_x / 2.0, 0.0),
                        gaussian(rng, 0.1) + field_y / 2.0,
                        gaussian(rng, 0.2) - 1.57,
                    )
                }
            }
            Self::OpponentHalf { min_x, min_y, max_x, max_y } | Self::OwnHalf { min_x, min_y, max_x, max_y } => {
                RobotState::new(uniform(rng, min_x, max_x), uniform(rng, min_y, max_y), uniform(rng, -PI, PI))
            }
            Self::Position { x, y } => {
                RobotState::new(gaussian(rng, 0.4) + x, gaussian(rng, 0.4) + y, uniform(rng, -PI, PI))
            }
            Self::Pose { x, y, theta } => {
                RobotState::new(gaussian(rng, 0.1) + x, gaussian(rng, 0.1) + y, gaussian(rng, 0.1) + theta)
            }
        }
    }
}

fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}

/// Covariance of the best `percentage` percent of the particles (6x6 row major), with the same rounding as
/// the original implementation
pub fn covariance(pf: &ParticleFilter<RobotState>, percentage: f64) -> Vec<f64> {
    let num = pf.num_to_consider(percentage);
    let particles: &[Particle<RobotState>] = pf.particles();
    let (mut xi, mut yi, mut sin_i, mut cos_i) = (0.0, 0.0, 0.0, 0.0);
    for p in particles.iter().take(num) {
        xi += round4(p.state.x);
        yi += round4(p.state.y);
        sin_i += round4(p.state.sin_theta);
        cos_i += round4(p.state.cos_theta);
    }
    let n = num as f64;
    let mean = pf.best_x_percent_estimate(percentage);
    let x_mean = round4(mean.x);
    let y_mean = round4(mean.y);
    let xi_mean = round4(xi - n * x_mean);
    let yi_mean = round4(yi - n * y_mean);
    let mut pos0 = round4((xi_mean * xi_mean) / n);
    let mut pos1 = round4((xi_mean * yi_mean) / n);
    let mut pos7 = round4((yi_mean * yi_mean) / n);
    let cos_i = round4(cos_i);
    let sin_i = round4(sin_i);
    let r = round4(cos_i.hypot(sin_i));
    let r_mean = round4(r / n);
    let mut pos35 = round4(1.0 - r_mean);
    for v in [&mut pos0, &mut pos1, &mut pos7] {
        if *v == 0.0 {
            *v = 0.0; // normalizes -0.0
        }
    }
    pos35 = pos35.clamp(0.0, 1.0);
    let mut cov = vec![0.0; 36];
    cov[0] = pos0;
    cov[1] = pos1;
    cov[6] = pos1;
    cov[7] = pos7;
    cov[35] = pos35;
    cov
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn angles() {
        assert!((signed_angle(3.0 * PI / 2.0) + PI / 2.0).abs() < 1e-12);
        let (a, r) = cartesian_to_polar(0.0, 2.0);
        assert!((a - PI / 2.0).abs() < 1e-12 && (r - 2.0).abs() < 1e-12);
        let s = RobotState::new(1.0, 2.0, 0.5);
        let back = RobotState::from_iso(&s.iso());
        assert!((back.theta() - 0.5).abs() < 1e-12 && (back.x - 1.0).abs() < 1e-12);
    }
}
