//! ZED camera node: publishes the left rectified image (`foxglove.RawImage`, `bgra8`) and its calibration
//! (`foxglove.CameraCalibration`) with the topics of the former ZED ROS wrapper, which the simulation uses too.

use std::{
    path::PathBuf,
    sync::{Arc, mpsc},
    time::Duration,
};

use anyhow::{Context as _, Result, anyhow};
use bitbots_core::{
    Node, Params, Publisher, Qos, Time,
    msgs::foxglove::{CameraCalibration, RawImage},
};
use bitbots_zed::{
    camera::{Camera, CameraSettings, Frame, Grab, Intrinsics},
    ffi::{self, Api, VideoSetting},
};

/// Install location of the C API
const DEFAULT_LIBRARY: &str = "/usr/local/zed/lib/libsl_zed_c.so";
/// Time between attempts to open the camera
const RETRY: Duration = Duration::from_secs(1);
/// Consecutive failed grabs after which the camera is opened again
const MAX_FAILED_GRABS: u32 = 10;

#[derive(Params, Clone, Debug)]
struct Topics {
    /// Topic of the left rectified image
    #[param(default = "zed/zed_node/rgb/image_rect_color", read_only)]
    image: String,
    /// Topic of the calibration of the image
    #[param(default = "zed/zed_node/rgb/camera_info", read_only)]
    camera_info: String,
}

#[derive(Params, Clone, Debug)]
struct Video {
    #[param(default = 4, min = 0, max = 8, read_only)]
    brightness: i64,
    #[param(default = 4, min = 0, max = 8, read_only)]
    contrast: i64,
    #[param(default = 0, min = 0, max = 11, read_only)]
    hue: i64,
    #[param(default = 4, min = 0, max = 8, read_only)]
    saturation: i64,
    #[param(default = 4, min = 0, max = 8, read_only)]
    sharpness: i64,
    #[param(default = 8, min = 1, max = 9, read_only)]
    gamma: i64,
    /// Automatic exposure and gain (otherwise `exposure` and `gain` are used)
    #[param(default = false, read_only)]
    auto_exposure_gain: bool,
    #[param(default = 15, min = 0, max = 100, read_only)]
    exposure: i64,
    #[param(default = 100, min = 0, max = 100, read_only)]
    gain: i64,
    #[param(default = true, read_only)]
    auto_whitebalance: bool,
    /// In hundreds of Kelvin, only without `auto_whitebalance`
    #[param(default = 42, min = 28, max = 65, read_only)]
    whitebalance_temperature: i64,
}

#[derive(Params, Clone, Debug)]
struct Config {
    /// Path (or name for the dynamic loader) of the C API of the ZED SDK
    #[param(default = DEFAULT_LIBRARY, read_only)]
    library: String,
    /// Frame of the images, the optical frame of the left camera
    #[param(default = "zed_left_camera_optical_frame", read_only)]
    frame_id: String,
    /// Resolution of the camera (`SL_RESOLUTION` without the prefix)
    #[param(default = "VGA", read_only)]
    resolution: String,
    /// Capture rate of the camera; the SDK uses the closest rate the camera supports
    #[param(default = 120, min = 0, max = 120, read_only)]
    grab_frame_rate: i64,
    /// Rate of the published images
    #[param(default = 10.0, min = 0.1, max = 120.0, read_only)]
    publish_rate: f64,
    /// Flip the image (camera mounted upside down)
    #[param(default = false, read_only)]
    flip: bool,
    /// Correction of the factory calibration when the camera is opened
    #[param(default = true, read_only)]
    self_calibration: bool,
    /// Serial number of the camera (0: any)
    #[param(default = 0, min = 0, read_only)]
    serial_number: i64,
    /// Time the SDK tries to open the camera in seconds
    #[param(default = 5.0, min = 0.0, read_only)]
    open_timeout: f64,
    topics: Topics,
    video: Video,
}

impl Config {
    fn camera_settings(&self) -> Result<CameraSettings> {
        let resolution =
            ffi::RESOLUTIONS.iter().find(|(name, _)| *name == self.resolution).map(|(_, v)| *v).ok_or_else(|| {
                anyhow!("Unknown resolution '{}' (one of {:?})", self.resolution, ffi::RESOLUTIONS.map(|r| r.0))
            })?;
        let v = &self.video;
        let mut video = vec![
            (VideoSetting::Brightness, v.brightness),
            (VideoSetting::Contrast, v.contrast),
            (VideoSetting::Hue, v.hue),
            (VideoSetting::Saturation, v.saturation),
            (VideoSetting::Sharpness, v.sharpness),
            (VideoSetting::Gamma, v.gamma),
            // Before exposure and gain, which only apply without the automatic
            (VideoSetting::AecAgc, i64::from(v.auto_exposure_gain)),
        ];
        if !v.auto_exposure_gain {
            video.extend([(VideoSetting::Exposure, v.exposure), (VideoSetting::Gain, v.gain)]);
        }
        video.push((VideoSetting::WhitebalanceAuto, i64::from(v.auto_whitebalance)));
        if !v.auto_whitebalance {
            // The SDK takes Kelvin
            video.push((VideoSetting::WhitebalanceTemperature, v.whitebalance_temperature * 100));
        }
        Ok(CameraSettings {
            resolution,
            grab_frame_rate: self.grab_frame_rate as i32,
            publish_rate: self.publish_rate as f32,
            flip: self.flip,
            self_calibration: self.self_calibration,
            serial_number: u32::try_from(self.serial_number).context("serial_number is too large")?,
            open_timeout: self.open_timeout as f32,
            video: video.into_iter().map(|(setting, value)| (setting, value as i32)).collect(),
        })
    }
}

/// Calibration of the rectified image: pinhole camera without distortion
fn calibration(frame_id: &str, stamp: Time, width: u32, height: u32, i: Intrinsics) -> CameraCalibration {
    CameraCalibration {
        timestamp: Some(stamp.to_timestamp()),
        frame_id: frame_id.to_string(),
        width,
        height,
        distortion_model: "plumb_bob".to_string(),
        d: vec![0.0; 5],
        k: vec![i.fx, 0.0, i.cx, 0.0, i.fy, i.cy, 0.0, 0.0, 1.0],
        r: vec![1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        p: vec![i.fx, 0.0, i.cx, 0.0, 0.0, i.fy, i.cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }
}

struct Driver {
    node: Node,
    api: Arc<Api>,
    settings: CameraSettings,
    frame_id: String,
    images: Publisher<RawImage>,
    camera_info: Publisher<CameraCalibration>,
}

impl Driver {
    /// Owns the camera on its own thread (the SDK calls block) until `stop` is signalled or dropped
    fn run(self, stop: mpsc::Receiver<()>) {
        loop {
            match Camera::open(self.api.clone(), &self.settings) {
                Ok(mut camera) => {
                    tracing::info!("ZED camera opened");
                    if let Err(e) = self.publish_images(&mut camera, &stop) {
                        tracing::error!("{e:#}, opening the camera again");
                    } else {
                        return;
                    }
                }
                Err(e) => tracing::error!("{e:#}, retrying"),
            }
            // Waiting for the hardware, independent of the node clock
            if !matches!(stop.recv_timeout(RETRY), Err(mpsc::RecvTimeoutError::Timeout)) {
                return;
            }
        }
    }

    fn publish_images(&self, camera: &mut Camera, stop: &mpsc::Receiver<()>) -> Result<()> {
        let mut failed = 0;
        while matches!(stop.try_recv(), Err(mpsc::TryRecvError::Empty)) {
            match camera.grab() {
                Ok(Grab::Frame(frame)) => {
                    failed = 0;
                    self.publish(frame, camera.intrinsics)?;
                }
                Ok(Grab::Skipped(code)) => {
                    tracing::debug!("No image (SDK warning code {code})");
                    failed += 1;
                }
                Err(e) => {
                    tracing::warn!("{e:#}");
                    failed += 1;
                    // Failed grabs return immediately
                    if !matches!(stop.recv_timeout(RETRY / MAX_FAILED_GRABS), Err(mpsc::RecvTimeoutError::Timeout)) {
                        break;
                    }
                }
            }
            if failed >= MAX_FAILED_GRABS {
                return Err(anyhow!("No image from the camera"));
            }
        }
        Ok(())
    }

    fn publish(&self, frame: Frame, intrinsics: Intrinsics) -> Result<()> {
        // The time of the capture on the node clock
        let now = self.node.clock().now();
        let stamp = Time::from_nanos(now.as_nanos() - frame.age_ns as i64);
        self.camera_info.publish(&calibration(&self.frame_id, stamp, frame.width, frame.height, intrinsics))?;
        self.images.publish(&RawImage {
            timestamp: Some(stamp.to_timestamp()),
            frame_id: self.frame_id.clone(),
            width: frame.width,
            height: frame.height,
            encoding: "bgra8".to_string(),
            step: frame.step,
            data: frame.data.into(),
        })?;
        Ok(())
    }
}

/// Stops the camera thread and waits until it closed the camera, also if the node is shut down
struct CameraThread {
    stop: Option<mpsc::Sender<()>>,
    thread: Option<std::thread::JoinHandle<()>>,
}

impl Drop for CameraThread {
    fn drop(&mut self) {
        drop(self.stop.take());
        if let Some(thread) = self.thread.take()
            && thread.join().is_err()
        {
            tracing::error!("The camera thread panicked");
        }
    }
}

async fn run(node: Node) -> Result<()> {
    let config = node.params::<Config>()?.get();
    let settings = config.camera_settings()?;
    let api = Arc::new(Api::load(&PathBuf::from(&config.library))?);
    let driver = Driver {
        images: node.publisher(&config.topics.image, Qos::default().depth(1)).await?,
        camera_info: node.publisher(&config.topics.camera_info, Qos::default().depth(1)).await?,
        frame_id: config.frame_id.clone(),
        node: node.clone(),
        api,
        settings,
    };
    let (stop, stopped) = mpsc::channel();
    let _camera = CameraThread {
        stop: Some(stop),
        thread: Some(std::thread::Builder::new().name("zed_camera".into()).spawn(move || driver.run(stopped))?),
    };
    node.wait_for_shutdown().await;
    Ok(())
}

fn main() -> Result<()> {
    bitbots_core::run("zed_camera", run)
}
