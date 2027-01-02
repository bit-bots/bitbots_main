use futures::StreamExt;
use glam::{EulerRot, Quat};
use r2r::{
    geometry_msgs::msg::{Quaternion, Transform, TransformStamped, Vector3},
    std_msgs::msg::Header,
    tf2_msgs::msg::TFMessage,
    Clock, RosParams,
};
use std::sync::{Arc, Mutex as StdMutex};

#[derive(RosParams, Debug, Default, Clone)]
struct CalibrationParams {
    /// Parent frame for the calibration transform
    parent_frame: String,
    /// Child frame for the calibration transform
    child_frame: String,
    /// Roll offset in radians
    offset_x: f32,
    /// Pitch offset in radians
    offset_y: f32,
    /// Yaw offset in radians
    offset_z: f32,
}

// Only two tasks run concurrently (a blocking spin loop and parameter/signal
// handlers), so keep the Tokio pool minimal instead of spawning one worker per
// host CPU core.
#[tokio::main(flavor = "multi_thread", worker_threads = 2)]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "bitbots_extrinsic_calibration", "")?;
    let nl = node.logger().to_string();

    // Initialize parameter handling
    let params = Arc::new(StdMutex::new(CalibrationParams::default()));
    let (parameter_handler, mut parameter_events) =
        node.make_derived_parameter_handler(params.clone())?;
    tokio::task::spawn(parameter_handler);

    let tf_static_broadcaster =
        node.create_publisher("/tf_static", r2r::QosProfile::default().transient_local())?;
    let ros_clock = node.get_ros_clock();

    // Publish once at startup with the currently configured parameters
    {
        let params = params.lock().unwrap();
        publish_calibration(&nl, &params, &ros_clock, &tf_static_broadcaster);
    }

    tokio::task::spawn(async move {
        while parameter_events.next().await.is_some() {
            r2r::log_info!(&nl, "Extrinsic parameter update");
            let params = params.lock().unwrap();
            publish_calibration(&nl, &params, &ros_clock, &tf_static_broadcaster);
        }
    });

    // Spin the node
    tokio::task::spawn(async move {
        loop {
            node.spin_once(std::time::Duration::from_millis(100));
            tokio::task::yield_now().await; // Let the other tasks run too
        }
    });

    // Await shutdown signal
    tokio::signal::ctrl_c().await?;

    Ok(())
}

fn publish_calibration(
    nl: &str,
    params: &CalibrationParams,
    ros_clock: &StdMutex<Clock>,
    tf_static_broadcaster: &r2r::Publisher<TFMessage>,
) {
    let now = match ros_clock.lock().unwrap().get_now() {
        Ok(now) => now,
        Err(err) => {
            r2r::log_error!(nl, "Failed to get current time: {err}");
            return;
        }
    };
    let quat = Quat::from_euler(
        EulerRot::ZYX,
        params.offset_z,
        params.offset_y,
        params.offset_x,
    );
    let message = TFMessage {
        transforms: vec![TransformStamped {
            header: Header {
                frame_id: params.parent_frame.clone(),
                stamp: Clock::to_builtin_time(&now),
            },
            child_frame_id: params.child_frame.clone(),
            transform: Transform {
                translation: Vector3::default(),
                rotation: Quaternion {
                    x: quat.x as f64,
                    y: quat.y as f64,
                    z: quat.z as f64,
                    w: quat.w as f64,
                },
            },
        }],
    };
    if let Err(err) = tf_static_broadcaster.publish(&message) {
        r2r::log_error!(nl, "Failed to publish updated transform: {err}");
    }
}
