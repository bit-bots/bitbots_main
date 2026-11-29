//! Vision node (port of the former C++ `bitbots_vision`): one RF-DETR network detects balls, robots and goal posts
//! and segments the field lines.
//!
//! Subscribes the camera image (`foxglove.RawImage`) and publishes the detections (`soccer_vision_2d_msgs`), the line
//! mask (`mono8`, detected objects painted out) and optionally a debug image (`bgr8`).

use std::{collections::HashMap, sync::Arc};

use anyhow::Result;
use bitbots_core::{
    Node, Params, Publisher, Qos, Time,
    msgs::{
        foxglove::RawImage,
        soccer_vision_2d_msgs::{Ball, BallArray, Goalpost, GoalpostArray, Robot, RobotArray},
        soccer_vision_attribute_msgs::{self, Confidence},
        std_msgs::Header,
        vision_msgs::{BoundingBox2D, Point2D, Pose2D},
    },
};
use bitbots_vision::{
    image::{BgrImage, MonoImage},
    model::{RfdetrModel, Thresholds, resolve_model_path},
    processing::{Candidate, suppress_candidates},
};

#[derive(Params, Clone, Debug)]
struct Topics {
    /// Topic of the input image
    #[param(default = "zed/zed_node/rgb/image_rect_color", read_only)]
    image: String,
    /// Topic to publish detected balls
    #[param(default = "balls_in_image", read_only)]
    balls: String,
    /// Topic to publish detected robots
    #[param(default = "robots_in_image", read_only)]
    robots: String,
    /// Topic to publish detected goal posts
    #[param(default = "goal_posts_in_image", read_only)]
    goalposts: String,
    /// Topic to publish the line segmentation mask
    #[param(default = "line_mask_in_image", read_only)]
    line_mask: String,
    /// Topic to publish the debug image
    #[param(default = "debug_image", read_only)]
    debug_image: String,
}

#[derive(Params, Clone, Debug)]
struct Model {
    /// Path to the RF-DETR model directory (with onnx/rfdetr.onnx and model_config.yaml); if it does not exist, it is
    /// resolved as the model package $CONDA_PREFIX/share/bitbots_model_<value>
    #[param(default = "2026_07_02_flo_yoeo_rf_detr_wm_torso_extension")]
    path: String,
}

#[derive(Params, Clone, Debug)]
struct Rfdetr {
    /// Softmax confidence threshold for the ball class; detections below this value are discarded
    #[param(default = 0.98, min = 0.0, max = 1.0)]
    ball_conf_threshold: f64,
    /// Softmax confidence threshold for the robot class; detections below this value are discarded
    #[param(default = 0.9, min = 0.0, max = 1.0)]
    robot_conf_threshold: f64,
    /// Softmax confidence threshold for the goalpost class; detections below this value are discarded
    #[param(default = 0.98, min = 0.0, max = 1.0)]
    goalpost_conf_threshold: f64,
    /// Softmax confidence threshold for any detection class without a dedicated threshold above
    #[param(default = 0.99, min = 0.0, max = 1.0)]
    default_conf_threshold: f64,
}

#[derive(Params, Clone, Debug)]
struct Components {
    /// Enable ball detection and publishing
    #[param(default = true)]
    ball_active: bool,
    /// Enable robot detection and publishing
    #[param(default = true)]
    robot_active: bool,
    /// Enable goal post detection and publishing
    #[param(default = false)]
    goalpost_active: bool,
    /// Enable line segmentation mask publishing
    #[param(default = true)]
    line_active: bool,
    /// Enable debug image publishing
    #[param(default = false)]
    debug_active: bool,
}

#[derive(Params, Clone, Debug)]
struct BallParams {
    /// Minimum confidence score to publish a ball candidate
    #[param(default = 0.5, min = 0.0, max = 1.0)]
    rating_threshold: f64,
    /// Maximum number of ball candidates to publish (sorted by confidence)
    #[param(default = 1, min = 0, max = 50)]
    max_count: i64,
}

#[derive(Params, Clone, Debug)]
struct Line {
    /// Post-sigmoid probability threshold of the line segmentation; pixels above it are line pixels
    #[param(default = 0.5, min = 0.0, max = 1.0)]
    mask_threshold: f64,
    /// Pixel margin to inflate the detected ball/goalpost/robot boxes before painting them out of the line mask
    #[param(default = 10, min = 0, max = 200)]
    suppress_margin_px: i64,
}

#[derive(Params, Clone, Debug)]
struct Config {
    topics: Topics,
    model: Model,
    rfdetr: Rfdetr,
    components: Components,
    ball: BallParams,
    line: Line,
}

impl Config {
    fn thresholds(&self) -> Thresholds {
        Thresholds {
            class_conf: HashMap::from([
                ("ball".to_string(), self.rfdetr.ball_conf_threshold as f32),
                ("robot".to_string(), self.rfdetr.robot_conf_threshold as f32),
                ("goalpost".to_string(), self.rfdetr.goalpost_conf_threshold as f32),
            ]),
            default_conf: self.rfdetr.default_conf_threshold as f32,
            line_mask: self.line.mask_threshold as f32,
        }
    }
}

// Debug colors (BGR)
const BALL: [u8; 3] = [0, 255, 0];
const ROBOT_UNKNOWN: [u8; 3] = [160, 160, 160];
const GOALPOSTS: [u8; 3] = [255, 255, 255];
const LINES: [u8; 3] = [255, 0, 0];

fn bounding_box(c: &Candidate) -> BoundingBox2D {
    BoundingBox2D {
        center: Some(Pose2D { position: Some(Point2D { x: c.center_x() as f64, y: c.center_y() as f64 }), theta: 0.0 }),
        size_x: c.width as f64,
        size_y: c.height as f64,
    }
}

fn confidence(c: &Candidate) -> Option<Confidence> {
    Some(Confidence { confidence: c.rating })
}

struct Publishers {
    balls: Publisher<BallArray>,
    robots: Publisher<RobotArray>,
    goalposts: Publisher<GoalpostArray>,
    line_mask: Publisher<RawImage>,
    debug_image: Publisher<RawImage>,
}

fn raw_image(header: &Header, width: usize, height: usize, encoding: &str, data: Vec<u8>) -> RawImage {
    let stamp = header.stamp.as_ref().map_or(Time::ZERO, Time::from_msg);
    RawImage {
        timestamp: Some(stamp.to_timestamp()),
        frame_id: header.frame_id.clone(),
        width: width as u32,
        height: height as u32,
        step: (data.len() / height.max(1)) as u32,
        encoding: encoding.to_string(),
        data: data.into(),
    }
}

/// The processing of one image (image_callback of the original)
fn process(
    model: &mut RfdetrModel,
    config: &Config,
    publishers: &Publishers,
    image: &RawImage,
    header: &Header,
) -> Result<()> {
    let bgr = BgrImage::from_raw(
        image.width as usize,
        image.height as usize,
        &image.encoding,
        image.step as usize,
        &image.data,
    )?;
    let debug_active = config.components.debug_active;
    let mut debug = debug_active.then(|| bgr.clone());
    let prediction = model.predict(&bgr, &config.thresholds())?;
    let candidates = |name: &str| prediction.detections.get(name).cloned().unwrap_or_default();

    if config.components.ball_active {
        let all = candidates("ball");
        let mut selected = Candidate::sort_by_rating(all.clone());
        let max_count = config.ball.max_count as usize;
        if max_count > 0 && selected.len() > max_count {
            selected.truncate(max_count);
        }
        let selected = Candidate::filter_by_rating(&selected, config.ball.rating_threshold as f32);
        if let Some(debug) = &mut debug {
            // All candidates thin, the selected ones thick
            for (list, thickness) in [(&all, 1), (&selected, 3)] {
                for c in list {
                    debug.draw_circle(c.center_x(), c.center_y(), c.radius(), BALL, thickness);
                }
            }
        }
        publishers.balls.publish(&BallArray {
            header: Some(header.clone()),
            balls: selected
                .iter()
                .map(|c| Ball {
                    bb: Some(bounding_box(c)),
                    center: Some(Point2D { x: c.center_x() as f64, y: c.center_y() as f64 }),
                    confidence: confidence(c),
                })
                .collect(),
        })?;
    }

    if config.components.robot_active {
        // The model has a single "robot" class without team colors
        let robots = candidates("robot");
        if let Some(debug) = &mut debug {
            for c in &robots {
                debug.draw_rectangle(c.x1, c.y1, c.x2(), c.y2(), ROBOT_UNKNOWN, 3);
            }
        }
        publishers.robots.publish(&RobotArray {
            header: Some(header.clone()),
            robots: robots
                .iter()
                .map(|c| Robot {
                    bb: Some(bounding_box(c)),
                    attributes: Some(soccer_vision_attribute_msgs::Robot {
                        team: soccer_vision_attribute_msgs::Robot::TEAM_UNKNOWN,
                        ..Default::default()
                    }),
                    confidence: confidence(c),
                })
                .collect(),
        })?;
    }

    if config.components.goalpost_active {
        let posts = candidates("goalpost");
        if let Some(debug) = &mut debug {
            for c in &posts {
                debug.draw_rectangle(c.x1, c.y1, c.x2(), c.y2(), GOALPOSTS, 3);
            }
        }
        publishers.goalposts.publish(&GoalpostArray {
            header: Some(header.clone()),
            posts: posts
                .iter()
                .map(|c| Goalpost { bb: Some(bounding_box(c)), confidence: confidence(c), ..Default::default() })
                .collect(),
        })?;
    }

    if config.components.line_active
        && let Some(mut mask) = prediction.line_mask
    {
        // All detected objects (before the rating filters) are painted out of the line mask
        let suppress: Vec<Candidate> = ["ball", "goalpost", "robot"].iter().flat_map(|n| candidates(n)).collect();
        suppress_candidates(&mut mask, &suppress, config.line.suppress_margin_px as i32);
        if let Some(debug) = &mut debug {
            debug.draw_mask(&mask, LINES, 0.5);
        }
        let MonoImage { width, height, data } = mask;
        publishers.line_mask.publish(&raw_image(header, width, height, "mono8", data))?;
    }

    if let Some(debug) = debug {
        publishers.debug_image.publish(&raw_image(header, debug.width, debug.height, "bgr8", debug.data))?;
    }
    Ok(())
}

async fn run(node: Node) -> Result<()> {
    let mut params = node.params::<Config>()?;
    let mut config = params.get();
    let depth = || Qos::default().depth(1);
    let publishers = Arc::new(Publishers {
        balls: node.publisher(&config.topics.balls, depth()).await?,
        robots: node.publisher(&config.topics.robots, depth()).await?,
        goalposts: node.publisher(&config.topics.goalposts, depth()).await?,
        line_mask: node.publisher(&config.topics.line_mask, depth()).await?,
        debug_image: node.publisher(&config.topics.debug_image, depth()).await?,
    });
    let images = node.subscriber::<RawImage>(&config.topics.image, Qos::sensor().depth(1)).await?;
    let mut model_path = resolve_model_path(&config.model.path);
    let mut model = {
        let path = model_path.clone();
        bitbots_core::compute(move || RfdetrModel::load(&path)).await?
    };
    tracing::info!("bitbots_vision ready ({} classes)", model.class_names().len());
    loop {
        let image = images.recv().await;
        // Pick up parameter changes; a new model path loads the model again
        if let Some(new) = params.get_if_changed() {
            config = new;
            let new_path = resolve_model_path(&config.model.path);
            if new_path != model_path {
                tracing::info!("Loading model from: {}", new_path.display());
                let path = new_path.clone();
                model = bitbots_core::compute(move || RfdetrModel::load(&path)).await?;
                model_path = new_path;
            }
        }
        let header = Header {
            stamp: image.timestamp.as_ref().map(|t| Time::from_timestamp(t).to_msg()),
            frame_id: image.frame_id.clone(),
        };
        // The network runs on the compute pool, so the node keeps serving parameters and introspection meanwhile
        let (cfg, pubs) = (config.clone(), publishers.clone());
        let (returned, result) = bitbots_core::compute(move || {
            let result = process(&mut model, &cfg, &pubs, &image, &header);
            (model, result)
        })
        .await;
        model = returned;
        if let Err(e) = result {
            tracing::error!("{e:#}");
        }
    }
}

fn main() -> Result<()> {
    let result = bitbots_core::run("bitbots_vision", run);
    if let Err(e) = &result {
        eprintln!("Error: {e:?}");
    }
    use std::io::Write as _;
    let _ = std::io::stdout().flush();
    let _ = std::io::stderr().flush();
    // The WebGPU provider of ONNX Runtime (Dawn) destroys its Vulkan instance in a static destructor after the Vulkan
    // loader was torn down, which crashes in the exit handlers. The node has shut down at this point, so the process
    // ends without running them.
    // SAFETY: _exit only ends the process
    unsafe { libc::_exit(if result.is_ok() { 0 } else { 1 }) }
}
