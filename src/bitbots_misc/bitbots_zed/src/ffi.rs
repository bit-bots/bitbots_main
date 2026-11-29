//! The part of the C API of the ZED SDK (<https://github.com/stereolabs/zed-c-api>) that the driver uses.
//!
//! The library (`libsl_zed_c.so`) is loaded at runtime. The structs and constants are copied from `types_c.h`; the
//! layout of the init parameters differs between SDK releases, so only the releases of [`SUPPORTED_SDK`] are accepted.
//! `tests/layout.rs` compares the structs with the layout a C compiler gives them (`tests/golden/generate.py`).

use std::{
    ffi::{CStr, c_char, c_int, c_uint, c_void},
    path::Path,
};

use anyhow::{Context as _, Result, bail};

/// SDK releases (major.minor) with the init parameters layout of [`InitParameters`]
pub const SUPPORTED_SDK: [&str; 3] = ["5.0", "5.1", "5.2"];

pub const INPUT_TYPE_USB: c_int = 0;
pub const FLIP_MODE_OFF: c_int = 0;
pub const DEPTH_MODE_NONE: c_int = 0;
pub const UNIT_METER: c_int = 2;
pub const COORDINATE_SYSTEM_IMAGE: c_int = 0;
pub const REFERENCE_FRAME_CAMERA: c_int = 1;
pub const VIEW_LEFT: c_int = 0;
pub const MEM_CPU: c_int = 0;

pub const SUCCESS: c_int = 0;

/// `SL_RESOLUTION` by name
pub const RESOLUTIONS: [(&str, c_int); 10] = [
    ("HD4K", 0),
    ("QHDPLUS", 1),
    ("HD2K", 2),
    ("HD1536", 3),
    ("HD1080", 4),
    ("HD1200", 5),
    ("HD720", 6),
    ("SVGA", 7),
    ("VGA", 8),
    ("AUTO", 9),
];

/// `SL_VIDEO_SETTINGS`
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VideoSetting {
    Brightness = 0,
    Contrast = 1,
    Hue = 2,
    Saturation = 3,
    Sharpness = 4,
    Gamma = 5,
    Gain = 6,
    Exposure = 7,
    AecAgc = 8,
    WhitebalanceTemperature = 10,
    WhitebalanceAuto = 11,
}

/// `SL_Resolution`
#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct Resolution {
    pub width: c_int,
    pub height: c_int,
}

/// `SL_InitParameters`
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct InitParameters {
    pub input_type: c_int,
    pub resolution: c_int,
    pub camera_fps: c_int,
    pub camera_device_id: c_int,
    pub camera_image_flip: c_int,
    pub camera_disable_self_calib: bool,
    pub enable_right_side_measure: bool,
    pub svo_real_time_mode: bool,
    pub depth_mode: c_int,
    pub depth_stabilization: c_int,
    pub depth_minimum_distance: f32,
    pub depth_maximum_distance: f32,
    pub coordinate_unit: c_int,
    pub coordinate_system: c_int,
    pub sdk_gpu_id: c_int,
    pub sdk_verbose: c_int,
    pub sensors_required: bool,
    pub enable_image_enhancement: bool,
    pub open_timeout_sec: f32,
    pub async_grab_camera_recovery: bool,
    pub grab_compute_capping_fps: f32,
    pub enable_image_validity_check: bool,
    pub maximum_working_resolution: Resolution,
}

/// `SL_RuntimeParameters`
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RuntimeParameters {
    pub reference_frame: c_int,
    pub enable_depth: bool,
    pub enable_fill_mode: bool,
    pub confidence_threshold: c_int,
    pub texture_confidence_threshold: c_int,
    pub remove_saturated_areas: bool,
}

/// The start of `SL_CameraParameters`, which is also the start of `SL_CalibrationParameters` (the left camera). Only
/// this part is read, it is the same in all releases.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct Pinhole {
    pub fx: f32,
    pub fy: f32,
    pub cx: f32,
    pub cy: f32,
}

type OpenCamera = unsafe extern "C" fn(
    c_int,
    *mut InitParameters,
    c_uint,
    *const c_char,
    *const c_char,
    c_int,
    *const c_char,
    *const c_char,
    *const c_char,
) -> c_int;

/// The functions of the loaded library
pub struct Api {
    pub create_camera: unsafe extern "C" fn(c_int) -> bool,
    pub open_camera: OpenCamera,
    pub close_camera: unsafe extern "C" fn(c_int),
    pub grab: unsafe extern "C" fn(c_int, *mut RuntimeParameters) -> c_int,
    pub set_camera_settings: unsafe extern "C" fn(c_int, c_int, c_int) -> c_int,
    pub get_calibration_parameters: unsafe extern "C" fn(c_int, bool) -> *const Pinhole,
    pub get_image_timestamp: unsafe extern "C" fn(c_int) -> u64,
    pub get_current_timestamp: unsafe extern "C" fn(c_int) -> u64,
    pub mat_create_new_empty: unsafe extern "C" fn() -> *mut c_void,
    pub mat_free: unsafe extern "C" fn(*mut c_void, c_int),
    pub mat_get_width: unsafe extern "C" fn(*mut c_void) -> c_int,
    pub mat_get_height: unsafe extern "C" fn(*mut c_void) -> c_int,
    pub mat_get_step_bytes: unsafe extern "C" fn(*mut c_void, c_int) -> c_int,
    pub mat_get_ptr: unsafe extern "C" fn(*mut c_void, c_int) -> *const u8,
    pub retrieve_image: unsafe extern "C" fn(c_int, *mut c_void, c_int, c_int, c_int, c_int, *mut c_void) -> c_int,
    /// Keeps the function pointers valid
    _library: libloading::Library,
}

/// True if the SDK version (e.g. `5.0.5`) has the supported struct layout
pub fn is_supported_sdk(version: &str) -> bool {
    let mut parts = version.trim().split('.');
    match (parts.next(), parts.next()) {
        (Some(major), Some(minor)) => SUPPORTED_SDK.contains(&format!("{major}.{minor}").as_str()),
        _ => false,
    }
}

impl Api {
    /// Loads the library and checks the version of the installed SDK
    pub fn load(path: &Path) -> Result<Self> {
        // SAFETY: loading runs the initializers of the SDK libraries, which is what linking against them does too
        let library = unsafe { libloading::Library::new(path) }.with_context(|| {
            format!(
                "Cannot load the C API of the ZED SDK from '{}' (build and install \
                 https://github.com/stereolabs/zed-c-api for the installed SDK version, see the README of bitbots_zed)",
                path.display()
            )
        })?;

        /// # Safety
        /// `T` has to be the signature of the symbol in `zed_interface.h`
        unsafe fn symbol<T: Copy>(library: &libloading::Library, name: &str) -> Result<T> {
            // SAFETY: the caller gives the signature of the symbol
            let symbol = unsafe { library.get::<T>(name.as_bytes()) };
            Ok(*symbol.with_context(|| format!("Symbol '{name}' is missing in the C API of the ZED SDK"))?)
        }

        // SAFETY: the signatures are those of `zed_interface.h`
        unsafe {
            let get_sdk_version: unsafe extern "C" fn() -> *const c_char = symbol(&library, "sl_get_sdk_version")?;
            // The string is allocated by the library on each call, so it is only requested once
            let version = get_sdk_version();
            if version.is_null() {
                bail!("The ZED SDK does not report a version");
            }
            let version = CStr::from_ptr(version).to_string_lossy().into_owned();
            if !is_supported_sdk(&version) {
                bail!(
                    "ZED SDK {version} is not supported: the init parameters of the C API changed between releases and \
                     the driver has the layout of {SUPPORTED_SDK:?} (see src/ffi.rs of bitbots_zed)"
                );
            }
            tracing::info!("ZED SDK {version}");

            Ok(Self {
                create_camera: symbol(&library, "sl_create_camera")?,
                open_camera: symbol(&library, "sl_open_camera")?,
                close_camera: symbol(&library, "sl_close_camera")?,
                grab: symbol(&library, "sl_grab")?,
                set_camera_settings: symbol(&library, "sl_set_camera_settings")?,
                get_calibration_parameters: symbol(&library, "sl_get_calibration_parameters")?,
                get_image_timestamp: symbol(&library, "sl_get_image_timestamp")?,
                get_current_timestamp: symbol(&library, "sl_get_current_timestamp")?,
                mat_create_new_empty: symbol(&library, "sl_mat_create_new_empty")?,
                mat_free: symbol(&library, "sl_mat_free")?,
                mat_get_width: symbol(&library, "sl_mat_get_width")?,
                mat_get_height: symbol(&library, "sl_mat_get_height")?,
                mat_get_step_bytes: symbol(&library, "sl_mat_get_step_bytes")?,
                mat_get_ptr: symbol(&library, "sl_mat_get_ptr")?,
                retrieve_image: symbol(&library, "sl_retrieve_image")?,
                _library: library,
            })
        }
    }
}
