//! Particle filter based self localization (port of the former C++ `bitbots_localization`).
//!
//! The node runs as one task: a `select!` loop over the filter timer, the measurement subscriptions,
//! the services and parameter updates, so no locks are needed. The particle scoring and the motion model
//! run in parallel on the rayon pool.

mod filter;
mod map;
mod model;
mod params;

use std::{path::PathBuf, sync::Arc, time::Duration};

use anyhow::{Context as _, Result};
use bitbots_core::{
    Node, Qos, Time,
    geometry::{self, Iso3},
    msgs::{
        Msg,
        bitbots_localization::{ResetFilter, SetPaused, reset_filter, set_paused},
        foxglove, geometry_msgs, soccer_vision_3d_msgs,
    },
    params::ParamHandle,
    pointcloud,
    tf::TfBuffer,
};
use filter::{ImportanceResampling, ParticleFilter};
use map::Map;
use model::{
    FieldDimensions, InitDistribution, Motion, Polar, RobotMotionModel, RobotPoseObservationModel, RobotState,
};
use params::Config;

const INIT_OWN_SIDELINE: i32 = reset_filter::Request::OWN_SIDELINE as i32;
const INIT_OPPONENT_HALF: i32 = reset_filter::Request::OPPONENT_HALF as i32;
const INIT_OWN_HALF: i32 = reset_filter::Request::OWN_HALF as i32;
const INIT_POSITION: i32 = reset_filter::Request::POSITION as i32;
const INIT_POSE: i32 = reset_filter::Request::POSE as i32;

struct Localization {
    node: Node,
    config: Arc<Config>,
    params: ParamHandle<Config>,
    field: FieldDimensions,
    field_name: String,
    fields_dir: PathBuf,
    tf: TfBuffer,
    tf_broadcaster: bitbots_core::tf::TfBroadcaster,

    pf: ParticleFilter<RobotState>,
    observation: RobotPoseObservationModel,
    motion: RobotMotionModel,
    lines: Option<Arc<Map>>,

    // Publishers
    pose_pub: bitbots_core::Publisher<geometry_msgs::PoseWithCovarianceStamped>,
    particles_pub: bitbots_core::Publisher<foxglove::SceneUpdate>,
    line_ratings_pub: bitbots_core::Publisher<foxglove::PointCloud>,
    goal_ratings_pub: bitbots_core::Publisher<foxglove::PointCloud>,
    field_pub: bitbots_core::Publisher<foxglove::Grid>,

    // Measurement buffers (latest message and the stamp it was used at)
    lines_msg: Option<foxglove::PointCloud>,
    goals_msg: Option<soccer_vision_3d_msgs::GoalpostArray>,
    last_stamp_lines: Time,
    last_stamp_goals: Time,

    estimate: RobotState,
    estimate_cov: Vec<f64>,
    previous_odom: (Iso3, Time),
    motion_step: Motion,
    step_count: i64,
    observe: bool,
    map_odom_last_published: Time,
    localization_last_published: Time,
}

fn stamp_of(header: Option<&bitbots_core::msgs::std_msgs::Header>) -> Time {
    header.and_then(|h| h.stamp.as_ref()).map_or(Time::ZERO, Time::from_msg)
}

impl Localization {
    async fn new(node: Node) -> Result<Self> {
        let params = node.params::<Config>()?;
        let config = params.get();
        let ros = &config.ros;

        let tf = node.tf().await?;
        // Wait for transforms to become available and init them
        let (odom, odom_stamp) = loop {
            match tf.wait_for(&ros.odom_frame, &ros.base_footprint_frame, Time::ZERO, Duration::from_secs(1)).await {
                Ok(_) => break tf.lookup_latest(&ros.odom_frame, &ros.base_footprint_frame)?,
                Err(_) => tracing::info!("Waiting for transform {} -> {}", ros.base_footprint_frame, ros.odom_frame),
            }
        };

        tracing::debug!("Odometry available, reading the field configuration from the blackboard");
        // Static global configuration from the blackboard
        let blackboard = node.blackboard();
        blackboard.wait_available(Duration::from_secs(20)).await?;
        let field = FieldDimensions {
            x: blackboard.get("field.size.x").await?,
            y: blackboard.get("field.size.y").await?,
            padding: blackboard.get("field.size.padding").await?,
        };
        let field_name: String = blackboard.get("field.name").await?;
        let fields_dir = bitbots_launch::find_package("bitbots_parameter_blackboard")?.join("config").join("fields");

        let pose_pub = node.publisher("pose_with_covariance", Qos::default().depth(1)).await?;
        let particles_pub = node.publisher(&ros.particle_publishing_topic, Qos::default().depth(1)).await?;
        let line_ratings_pub = node.publisher("line_ratings", Qos::default().depth(1)).await?;
        let goal_ratings_pub = node.publisher("goal_ratings", Qos::default().depth(1)).await?;
        let field_pub = node.publisher("field/map", Qos::latched()).await?;
        let tf_broadcaster = node.tf_broadcaster().await?;

        let observation = RobotPoseObservationModel::new(None, None, config.clone(), field);
        let motion = RobotMotionModel::new(&config);
        let resampling = ImportanceResampling {
            reset_weights: true,
            particle_reset_weight: config.particle_filter.weighting.particle_reset_weight,
        };
        let pf = ParticleFilter::new(config.particle_filter.particle_number as usize, resampling);
        let mut this = Self {
            node,
            config: config.clone(),
            params,
            field,
            field_name,
            fields_dir,
            tf,
            tf_broadcaster,
            pf,
            observation,
            motion,
            lines: None,
            pose_pub,
            particles_pub,
            line_ratings_pub,
            goal_ratings_pub,
            field_pub,
            lines_msg: None,
            goals_msg: None,
            last_stamp_lines: Time::ZERO,
            last_stamp_goals: Time::ZERO,
            estimate: RobotState::default(),
            estimate_cov: vec![0.0; 36],
            previous_odom: (odom, odom_stamp),
            motion_step: Motion::default(),
            step_count: 0,
            observe: true,
            map_odom_last_published: Time::ZERO,
            localization_last_published: Time::ZERO,
        };
        this.update_params(config, true)?;
        tracing::info!("Trying to initialize particle filter...");
        this.reset_filter(this.config.misc.init_mode, 0.0, 0.0, 0.0);
        Ok(this)
    }

    /// Recreates the components depending on the parameters (keeping the particles if possible)
    fn update_params(&mut self, config: Arc<Config>, initial: bool) -> Result<()> {
        if !initial {
            tracing::info!("Updating parameters...");
        }
        self.config = config.clone();
        let scoring = &config.particle_filter.scoring;
        self.lines = None;
        let mut goals = None;
        if scoring.lines.factor != 0.0 {
            let lines =
                Arc::new(Map::load(&self.fields_dir, &self.field_name, "lines.png", scoring.lines.out_of_field_score)?);
            // Publish the line map once (latched)
            self.field_pub.publish(&lines.grid_msg(&config.ros.map_frame, self.node.clock().now()))?;
            self.lines = Some(lines);
        }
        if scoring.goal.factor != 0.0 {
            goals = Some(Arc::new(Map::load(
                &self.fields_dir,
                &self.field_name,
                "goals.png",
                scoring.goal.out_of_field_score,
            )?));
        }
        let mut observation = RobotPoseObservationModel::new(self.lines.clone(), goals, config.clone(), self.field);
        observation.measurement_lines = std::mem::take(&mut self.observation.measurement_lines);
        observation.measurement_goals = std::mem::take(&mut self.observation.measurement_goals);
        self.observation = observation;
        self.motion = RobotMotionModel::new(&config);
        self.pf.resampling = ImportanceResampling {
            reset_weights: true,
            particle_reset_weight: config.particle_filter.weighting.particle_reset_weight,
        };
        Ok(())
    }

    fn new_filter(&self) -> ParticleFilter<RobotState> {
        ParticleFilter::new(self.config.particle_filter.particle_number as usize, self.pf.resampling.clone())
    }

    fn reset_filter(&mut self, mode: i32, x: f64, y: f64, angle: f64) {
        let mut rng = rand::rng();
        self.pf = self.new_filter();
        if mode != INIT_POSITION && mode != INIT_POSE {
            tracing::info!("reset filter");
            self.step_count = 0;
            // Increasing the noise helps with the initial localization
            self.motion.diffuse_multiplier = self.config.particle_filter.diffusion.starting_multiplier;
        }
        let distribution = match mode {
            INIT_OWN_SIDELINE => InitDistribution::own_sideline(&self.field),
            INIT_OPPONENT_HALF => InitDistribution::opponent_half(&self.field),
            INIT_OWN_HALF => InitDistribution::own_half(&self.field),
            INIT_POSITION => InitDistribution::Position { x, y },
            INIT_POSE => InitDistribution::Pose { x, y, theta: angle },
            other => {
                tracing::warn!("Unknown distribution type {other} or missing parameters");
                return;
            }
        };
        self.pf.draw_all_from(&distribution, &mut rng);
    }

    /// Odometry movement since `stamp` in the robot frame (identity if unavailable)
    fn movement_since(&self, stamp: Time) -> Iso3 {
        let ros = &self.config.ros;
        let at_measurement = self.tf.lookup(&ros.odom_frame, &ros.base_footprint_frame, stamp);
        let now = self.tf.lookup_latest(&ros.odom_frame, &ros.base_footprint_frame);
        match (at_measurement, now) {
            (Ok(then), Ok((now, _))) => then.inverse() * now,
            (Err(e), _) | (_, Err(e)) => {
                tracing::warn!("Could not acquire movement since measurement at time: {e} Assumed no movement.");
                Iso3::identity()
            }
        }
    }

    fn update_measurements(&mut self) {
        let scoring = &self.config.particle_filter.scoring;
        if let Some(msg) = &self.lines_msg {
            let stamp = msg.timestamp.as_ref().map_or(Time::ZERO, Time::from_timestamp);
            if stamp != self.last_stamp_lines && scoring.lines.factor != 0.0 {
                self.observation.measurement_lines =
                    pointcloud::fields(msg, ["x", "y"]).map(|[x, y]| model::cartesian_to_polar(x, y)).collect();
                self.observation.movement_since_lines_inv = self.movement_since(stamp).inverse();
                self.last_stamp_lines = stamp;
            }
        }
        if let Some(msg) = &self.goals_msg {
            let stamp = stamp_of(msg.header.as_ref());
            if scoring.goal.factor != 0.0 && stamp != self.last_stamp_goals {
                self.observation.measurement_goals = msg
                    .posts
                    .iter()
                    .filter_map(|p| p.bb.as_ref()?.center.as_ref()?.position)
                    .map(|p| model::cartesian_to_polar(p.x, p.y))
                    .collect();
                self.observation.movement_since_goals_inv = self.movement_since(stamp).inverse();
                self.last_stamp_goals = stamp;
            }
        }
    }

    fn get_motion(&mut self) {
        let ros = &self.config.ros;
        match self.tf.lookup_latest(&ros.odom_frame, &ros.base_footprint_frame) {
            Ok((now, stamp)) => {
                let movement = self.previous_odom.0.inverse() * now;
                self.motion_step = Motion {
                    linear_x: movement.translation.x,
                    linear_y: movement.translation.y,
                    angular_z: geometry::iso_yaw(&movement),
                };
                let dt = stamp.secs_since(self.previous_odom.1);
                if dt > 0.0 {
                    let misc = &self.config.misc;
                    let m = &self.motion_step;
                    if (m.linear_x / dt).abs() > misc.max_motion_linear
                        || (m.linear_y / dt).abs() > misc.max_motion_linear
                        || libm_remainder(m.angular_z / dt, 2.0 * std::f64::consts::PI).abs() > misc.max_motion_angular
                    {
                        self.motion_step = Motion::default();
                        tracing::warn!("Robot moved an unreasonable amount, dropping motion.");
                    }
                } else {
                    tracing::warn!("Time step delta of zero encountered! Odometry is unavailable.");
                }
                self.previous_odom = (now, stamp);
            }
            Err(e) => tracing::warn!("Could not acquire motion for odom transforms: {e}"),
        }
    }

    /// One filter step
    fn step(&mut self) -> Result<()> {
        self.step_count += 1;
        if let Some(config) = self.params.get_if_changed() {
            self.update_params(config, false)?;
        }
        if self.observe {
            self.update_measurements();
        }
        self.get_motion();
        let pf_config = &self.config.particle_filter;
        if self.step_count > i64::from(pf_config.diffusion.starting_steps_with_higher_diffusion) {
            self.motion.diffuse_multiplier = pf_config.diffusion.multiplier;
        }
        // The parallel parts block this worker thread for a moment, so tell tokio to move other tasks away
        let resample = self.step_count % i64::from(pf_config.resampling_interval.max(1)) == 0;
        tokio::task::block_in_place(|| {
            self.pf.drift(&self.motion, &self.motion_step);
            self.pf.diffuse(&self.motion);
            self.pf.measure(&self.observation);
            if resample {
                self.pf.resample(&mut rand::rng());
            }
        });
        self.publish_transforms()?;
        self.publish_pose_with_covariance()?;
        if self.config.ros.debug_visualization {
            self.publish_particle_markers()?;
            self.publish_ratings()?;
        }
        self.observation.clear_measurement();
        Ok(())
    }

    fn publish_transforms(&mut self) -> Result<()> {
        let ros = self.config.ros.clone();
        let percentage = f64::from(self.config.misc.percentage_best_particles);
        self.estimate = self.pf.best_x_percent_estimate(percentage);
        self.estimate_cov = model::covariance(&self.pf, percentage);
        let (odom_now, odom_stamp) = match self.tf.lookup_latest(&ros.odom_frame, &ros.base_footprint_frame) {
            Ok(v) => v,
            Err(e) => {
                tracing::warn!("Could not acquire odom transforms: {e}");
                (Iso3::identity(), Time::ZERO)
            }
        };
        // Localization transform (not the odom offset), once per odometry stamp
        let localization = geometry::iso_2d(self.estimate.x, self.estimate.y, self.estimate.theta());
        if self.localization_last_published != odom_stamp {
            self.localization_last_published = odom_stamp;
            self.tf_broadcaster.send(&ros.map_frame, &ros.publishing_frame, &localization, odom_stamp)?;
        }
        // Odom offset
        let now = self.node.clock().now();
        let map_odom = localization * odom_now.inverse();
        if self.map_odom_last_published != now {
            self.map_odom_last_published = now;
            self.tf_broadcaster.send(&ros.map_frame, &ros.odom_frame, &map_odom, now)?;
        }
        Ok(())
    }

    fn publish_pose_with_covariance(&self) -> Result<()> {
        let mut msg = geometry_msgs::PoseWithCovarianceStamped::new();
        msg.header = Some(self.node.clock().now().header(&self.config.ros.map_frame));
        msg.pose = Some(geometry_msgs::PoseWithCovariance {
            pose: Some(geometry::iso_to_pose(&geometry::iso_2d(
                self.estimate.x,
                self.estimate.y,
                self.estimate.theta(),
            ))),
            covariance: self.estimate_cov.clone(),
        });
        self.pose_pub.publish(&msg)
    }

    fn publish_particle_markers(&self) -> Result<()> {
        let now = self.node.clock().now();
        let max_weight = self.pf.max_weight();
        let arrows = self
            .pf
            .particles()
            .iter()
            .map(|p| foxglove::ArrowPrimitive {
                pose: Some(foxglove::Pose {
                    position: Some(foxglove::Vector3 { x: p.state.x, y: p.state.y, z: 0.0 }),
                    orientation: Some({
                        let q = geometry::quat_from_rpy(0.0, 0.0, p.state.theta());
                        foxglove::Quaternion { x: q.x, y: q.y, z: q.z, w: q.w }
                    }),
                }),
                shaft_length: 0.23,
                shaft_diameter: 0.04,
                head_length: 0.07,
                head_diameter: 0.04,
                color: Some(foxglove::Color { r: p.weight() / max_weight, g: 0.0, b: 0.0, a: 1.0 }),
            })
            .collect();
        self.particles_pub.publish(&foxglove::SceneUpdate {
            deletions: Vec::new(),
            entities: vec![foxglove::SceneEntity {
                timestamp: Some(now.to_timestamp()),
                frame_id: self.config.ros.map_frame.clone(),
                id: "pose_marker".into(),
                lifetime: Some(bitbots_core::msgs::google::protobuf::Duration { seconds: 1, nanos: 0 }),
                frame_locked: false,
                arrows,
                ..Default::default()
            }],
        })
    }

    fn publish_ratings(&self) -> Result<()> {
        let scoring = &self.config.particle_filter.scoring;
        if scoring.lines.factor != 0.0
            && let Some(map) = &self.lines
        {
            self.publish_rating(&self.observation.measurement_lines, map, &self.line_ratings_pub)?;
        }
        if scoring.goal.factor != 0.0
            && let Some(map) = &self.observation.goals
        {
            self.publish_rating(&self.observation.measurement_goals, map, &self.goal_ratings_pub)?;
        }
        Ok(())
    }

    fn publish_rating(
        &self,
        measurements: &[Polar],
        map: &Map,
        publisher: &bitbots_core::Publisher<foxglove::PointCloud>,
    ) -> Result<()> {
        let best = self.pf.best_x_percent_estimate(f64::from(self.config.misc.percentage_best_particles));
        let theta = best.theta();
        let points = measurements.iter().map(|m| {
            let (x, y) = Map::observation_in_map(best.x, best.y, theta, *m);
            let occupancy = map.occupancy(x, y);
            let (r, g) = if occupancy >= 0.0 { ((occupancy / 100.0) as f32, 0.0) } else { (0.0, 1.0) };
            [x as f32, y as f32, 0.0, r, g, 1.0, 1.0]
        });
        let cloud = pointcloud::from_points(
            &self.config.ros.map_frame,
            self.node.clock().now(),
            ["x", "y", "z", "red", "green", "blue", "alpha"],
            points,
        );
        publisher.publish(&cloud)
    }

    fn set_initial_pose(&mut self, msg: &geometry_msgs::PoseWithCovarianceStamped) {
        match self.tf.transform_pose_with_covariance(msg, &self.config.ros.map_frame) {
            Ok(pose) => {
                let p = pose.pose.and_then(|p| p.pose).unwrap_or_default();
                let iso = geometry::pose_to_iso(&p);
                self.reset_filter(INIT_POSE, iso.translation.x, iso.translation.y, geometry::iso_yaw(&iso));
            }
            Err(e) => tracing::warn!("Cannot use initial pose: {e}"),
        }
    }
}

/// IEEE remainder (like `std::remainder` in C++)
fn libm_remainder(x: f64, y: f64) -> f64 {
    x - (x / y).round_ties_even() * y
}

fn main() -> Result<()> {
    bitbots_core::run("bitbots_localization", |node| async move {
        let mut loc = Localization::new(node.clone()).await.context("Failed to initialize the localization")?;
        let ros = loc.config.ros.clone();
        let lines_sub =
            node.subscriber::<foxglove::PointCloud>(&ros.line_pointcloud_topic, Qos::default().depth(1)).await?;
        let goals_sub =
            node.subscriber::<soccer_vision_3d_msgs::GoalpostArray>(&ros.goal_topic, Qos::default().depth(1)).await?;
        let initial_pose_sub =
            node.subscriber::<geometry_msgs::PoseWithCovarianceStamped>("initialpose", Qos::default().depth(1)).await?;
        let mut reset_srv = node.service::<ResetFilter>("reset_localization").await?;
        let mut pause_srv = node.service::<SetPaused>("pause_localization").await?;
        let mut timer = node.clock().rate(f64::from(loc.config.particle_filter.rate));
        loop {
            tokio::select! {
                _ = timer.tick() => loc.step()?,
                msg = lines_sub.recv() => loc.lines_msg = Some(msg),
                msg = goals_sub.recv() => loc.goals_msg = Some(msg),
                msg = initial_pose_sub.recv() => loc.set_initial_pose(&msg),
                Some(req) = reset_srv.recv() => {
                    let r = &req.request;
                    loc.reset_filter(r.init_mode as i32, f64::from(r.x), f64::from(r.y), f64::from(r.angle));
                    req.respond(&reset_filter::Response { success: true })?;
                }
                Some(req) = pause_srv.recv() => {
                    loc.observe = !req.request.paused;
                    req.respond(&set_paused::Response { success: true })?;
                }
            }
        }
    })
}

#[cfg(test)]
mod tests {
    #![allow(clippy::disallowed_methods)] // Benchmark timing

    use super::*;
    use crate::filter::StateDistribution as _;

    fn config() -> Arc<Config> {
        let mut c = <Config as bitbots_core::params::Params>::defaults();
        c.particle_filter.scoring.lines.factor = 1.0;
        Arc::new(c)
    }

    /// Line measurements (robot relative polar coordinates) as seen from `truth`
    fn synthetic_lines(map: &Map, truth: &RobotState) -> Vec<Polar> {
        let mut out = Vec::new();
        for i in -250..=250 {
            for j in -250..=250 {
                let (x, y) = (f64::from(i) * 0.02, f64::from(j) * 0.02);
                let (dx, dy) = (x - truth.x, y - truth.y);
                if dx.hypot(dy) < 2.5 && map.occupancy(x, y) > 0.9 && (i + j) % 3 == 0 {
                    let (angle, radius) = model::cartesian_to_polar(dx, dy);
                    out.push((angle - truth.theta(), radius));
                }
            }
        }
        out
    }

    #[test]
    fn converges_to_true_pose() {
        let dir = bitbots_launch::find_package("bitbots_parameter_blackboard").unwrap().join("config/fields");
        let map = Arc::new(Map::load(&dir, "labor", "lines.png", 0.0).unwrap());
        let config = config();
        let field = FieldDimensions { x: 5.0, y: 3.87, padding: 0.16 };
        let truth = RobotState::new(-1.0, 0.6, 0.4);
        let mut obs = RobotPoseObservationModel::new(Some(map.clone()), None, config.clone(), field);
        obs.measurement_lines = synthetic_lines(&map, &truth);
        assert!(obs.measurement_lines.len() > 100, "{}", obs.measurement_lines.len());
        let mut motion = RobotMotionModel::new(&config);
        let resampling = ImportanceResampling { reset_weights: true, particle_reset_weight: 0.01 };
        let mut pf = ParticleFilter::new(1000, resampling);
        let mut rng = rand::rng();
        pf.draw_all_from(&InitDistribution::Pose { x: -0.7, y: 0.3, theta: 0.1 }, &mut rng);
        let _ = InitDistribution::own_half(&field).draw(&mut rng);
        let start = std::time::Instant::now();
        for step in 0..60 {
            motion.diffuse_multiplier = if step < 30 { 0.05 } else { 0.001 };
            pf.drift(&motion, &Motion::default());
            pf.diffuse(&motion);
            pf.measure(&obs);
            if step % 2 == 0 {
                pf.resample(&mut rng);
            }
        }
        let per_step = start.elapsed() / 60;
        let est = pf.best_x_percent_estimate(10.0);
        eprintln!(
            "estimate ({:.3}, {:.3}, {:.3}) truth ({:.3}, {:.3}, {:.3}), {per_step:?} per step for 1000 particles x {} points on {} threads",
            est.x,
            est.y,
            est.theta(),
            truth.x,
            truth.y,
            truth.theta(),
            obs.measurement_lines.len(),
            rayon::current_num_threads()
        );
        assert!((est.x - truth.x).hypot(est.y - truth.y) < 0.15, "position error too large");
        assert!(model::signed_angle(est.theta() - truth.theta()).abs() < 0.15, "orientation error too large");
        let cov = model::covariance(&pf, 10.0);
        assert!(cov[0] >= 0.0 && cov[35] >= 0.0 && cov[35] <= 1.0);
    }
}
