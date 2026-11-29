//! One opened ZED camera: left rectified image (BGRA) and its intrinsics, without depth.

use std::{ffi::c_int, sync::Arc};

use anyhow::{Result, bail};

use crate::ffi::{self, Api, InitParameters, Resolution, RuntimeParameters, VideoSetting};

/// Settings for opening the camera
#[derive(Clone, Debug)]
pub struct CameraSettings {
    /// `SL_RESOLUTION`
    pub resolution: c_int,
    pub grab_frame_rate: c_int,
    /// Upper limit of the grab rate, which is the rate of the published images
    pub publish_rate: f32,
    pub flip: bool,
    pub self_calibration: bool,
    /// Serial number of the camera (0: any)
    pub serial_number: u32,
    pub open_timeout: f32,
    /// Video settings in the order they are applied
    pub video: Vec<(VideoSetting, c_int)>,
}

impl CameraSettings {
    pub fn init_parameters(&self) -> InitParameters {
        // The C API takes all fields, the SDK defaults do not apply
        InitParameters {
            input_type: ffi::INPUT_TYPE_USB,
            resolution: self.resolution,
            camera_fps: self.grab_frame_rate,
            camera_device_id: 0,
            camera_image_flip: if self.flip { 1 } else { ffi::FLIP_MODE_OFF },
            camera_disable_self_calib: !self.self_calibration,
            enable_right_side_measure: false,
            svo_real_time_mode: false,
            depth_mode: ffi::DEPTH_MODE_NONE,
            depth_stabilization: 30,
            depth_minimum_distance: 0.1,
            depth_maximum_distance: 10.0,
            coordinate_unit: ffi::UNIT_METER,
            coordinate_system: ffi::COORDINATE_SYSTEM_IMAGE,
            sdk_gpu_id: -1,
            sdk_verbose: 1,
            sensors_required: false,
            enable_image_enhancement: true,
            open_timeout_sec: self.open_timeout,
            async_grab_camera_recovery: false,
            grab_compute_capping_fps: self.publish_rate,
            enable_image_validity_check: true,
            maximum_working_resolution: Resolution::default(),
        }
    }
}

/// Intrinsics of the rectified left image in pixels (no distortion)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Intrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

/// One image (BGRA, `height` rows of `step` bytes)
#[derive(Debug)]
pub struct Frame {
    pub width: u32,
    pub height: u32,
    pub step: u32,
    pub data: Vec<u8>,
    /// Time since the capture of the image in nanoseconds
    pub age_ns: u64,
}

/// Result of waiting for the next image
#[derive(Debug)]
pub enum Grab {
    Frame(Frame),
    /// The SDK reports a warning (e.g. a corrupted image or a rebooting camera), no image
    Skipped(c_int),
}

/// The camera id of the C API (an index of its camera instances)
const ID: c_int = 0;

pub struct Camera {
    api: Arc<Api>,
    mat: *mut std::ffi::c_void,
    pub intrinsics: Intrinsics,
}

impl Camera {
    pub fn open(api: Arc<Api>, settings: &CameraSettings) -> Result<Self> {
        let mut init = settings.init_parameters();
        let empty = c"".as_ptr();
        // SAFETY: the parameters have the layout of the checked SDK version and the strings are valid for the call
        let error = unsafe {
            // False if the instance already exists, which is fine when reopening
            (api.create_camera)(ID);
            (api.open_camera)(ID, &mut init, settings.serial_number, empty, empty, 0, empty, empty, empty)
        };
        // Negative codes are warnings, the camera is usable
        if error > ffi::SUCCESS {
            // SAFETY: the instance exists
            unsafe { (api.close_camera)(ID) };
            bail!("Cannot open the ZED camera (SDK error code {error}, see SL_ERROR_CODE)");
        }

        // SAFETY: the camera is open; the calibration starts with the intrinsics of the left camera. The SDK allocates
        // it on each call, so it is read once per opening.
        let intrinsics = unsafe {
            let calibration = (api.get_calibration_parameters)(ID, false);
            calibration.as_ref().map(|c| Intrinsics {
                fx: c.fx.into(),
                fy: c.fy.into(),
                cx: c.cx.into(),
                cy: c.cy.into(),
            })
        };
        let Some(intrinsics) = intrinsics.filter(|i| i.fx > 0.0 && i.fy > 0.0) else {
            // SAFETY: the instance exists
            unsafe { (api.close_camera)(ID) };
            bail!("The ZED camera has no valid calibration");
        };

        for (setting, value) in &settings.video {
            // SAFETY: the camera is open
            let error = unsafe { (api.set_camera_settings)(ID, *setting as c_int, *value) };
            if error != ffi::SUCCESS {
                tracing::warn!("Cannot set the video setting {setting:?} to {value} (SDK error code {error})");
            }
        }

        // SAFETY: creates an empty image of the SDK, freed on drop
        let mat = unsafe { (api.mat_create_new_empty)() };
        Ok(Self { api, mat, intrinsics })
    }

    /// Waits for the next image (blocking)
    pub fn grab(&mut self) -> Result<Grab> {
        let mut runtime = RuntimeParameters {
            reference_frame: ffi::REFERENCE_FRAME_CAMERA,
            enable_depth: false,
            enable_fill_mode: false,
            confidence_threshold: 95,
            texture_confidence_threshold: 100,
            remove_saturated_areas: false,
        };
        let api = &self.api;
        // SAFETY: the camera is open and `mat` is an image of the SDK. The image data is copied before the next call
        // that could change it.
        unsafe {
            let error = (api.grab)(ID, &mut runtime);
            if error < ffi::SUCCESS {
                return Ok(Grab::Skipped(error));
            }
            if error != ffi::SUCCESS {
                bail!("Cannot grab an image (SDK error code {error})");
            }
            // Width and height 0: the resolution of the camera
            let error = (api.retrieve_image)(ID, self.mat, ffi::VIEW_LEFT, ffi::MEM_CPU, 0, 0, std::ptr::null_mut());
            if error != ffi::SUCCESS {
                bail!("Cannot retrieve the image (SDK error code {error})");
            }
            let width = (api.mat_get_width)(self.mat);
            let height = (api.mat_get_height)(self.mat);
            let step = (api.mat_get_step_bytes)(self.mat, ffi::MEM_CPU);
            let data = (api.mat_get_ptr)(self.mat, ffi::MEM_CPU);
            if data.is_null() || width <= 0 || height <= 0 || i64::from(step) < i64::from(width) * 4 {
                bail!("The SDK returned an invalid image ({width}x{height}, {step} bytes per row)");
            }
            let data = std::slice::from_raw_parts(data, step as usize * height as usize).to_vec();
            // Both times are of the clock of the SDK, so their difference is independent of the node clock
            let age_ns = (api.get_current_timestamp)(ID).saturating_sub((api.get_image_timestamp)(ID));
            Ok(Grab::Frame(Frame { width: width as u32, height: height as u32, step: step as u32, data, age_ns }))
        }
    }
}

impl Drop for Camera {
    fn drop(&mut self) {
        // SAFETY: `mat` was created by the SDK and is not used afterwards
        unsafe {
            (self.api.mat_free)(self.mat, ffi::MEM_CPU);
            (self.api.close_camera)(ID);
        }
    }
}
