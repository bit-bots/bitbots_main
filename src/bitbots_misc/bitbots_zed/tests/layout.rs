//! The structs and constants of `ffi` against the layout of the headers of the supported releases
//! (`golden/layout.json`, generated with `golden/generate.py`).

use std::mem::{offset_of, size_of};

use bitbots_zed::ffi::{self, InitParameters, Pinhole, Resolution, RuntimeParameters, VideoSetting};

fn golden() -> serde_json::Map<String, serde_json::Value> {
    serde_json::from_str(include_str!("golden/layout.json")).unwrap()
}

macro_rules! offsets {
    ($type:ty, $($field:ident),+) => {
        vec![("size", size_of::<$type>()), $((stringify!($field), offset_of!($type, $field))),+]
    };
}

#[test]
fn golden_covers_the_supported_releases() {
    for release in golden().keys() {
        assert!(ffi::is_supported_sdk(release.trim_start_matches('v')), "{release}");
    }
    assert!(golden().len() >= 2);
}

#[test]
fn struct_layout() {
    let structs = [
        (
            "SL_InitParameters",
            offsets!(
                InitParameters,
                input_type,
                resolution,
                camera_fps,
                camera_device_id,
                camera_image_flip,
                camera_disable_self_calib,
                enable_right_side_measure,
                svo_real_time_mode,
                depth_mode,
                depth_stabilization,
                depth_minimum_distance,
                depth_maximum_distance,
                coordinate_unit,
                coordinate_system,
                sdk_gpu_id,
                sdk_verbose,
                sensors_required,
                enable_image_enhancement,
                open_timeout_sec,
                async_grab_camera_recovery,
                grab_compute_capping_fps,
                enable_image_validity_check,
                maximum_working_resolution
            ),
        ),
        (
            "SL_RuntimeParameters",
            offsets!(
                RuntimeParameters,
                reference_frame,
                enable_depth,
                enable_fill_mode,
                confidence_threshold,
                texture_confidence_threshold,
                remove_saturated_areas
            ),
        ),
        ("SL_Resolution", offsets!(Resolution, width, height)),
    ];
    for (release, layout) in golden() {
        for (name, fields) in &structs {
            let expected = &layout["structs"][name];
            assert_eq!(expected.as_object().unwrap().len(), fields.len(), "{release} {name}: field count");
            for (field, value) in fields {
                assert_eq!(expected[field].as_u64(), Some(*value as u64), "{release} {name}.{field}");
            }
        }
        // Only the intrinsics at the start of the calibration are read (the struct grew in later releases)
        for (field, value) in [
            ("fx", offset_of!(Pinhole, fx)),
            ("fy", offset_of!(Pinhole, fy)),
            ("cx", offset_of!(Pinhole, cx)),
            ("cy", offset_of!(Pinhole, cy)),
        ] {
            assert_eq!(layout["structs"]["SL_CameraParameters"][field].as_u64(), Some(value as u64), "{release}");
        }
        assert_eq!(layout["structs"]["SL_CalibrationParameters"]["left_cam"].as_u64(), Some(0), "{release}");
    }
}

#[test]
fn constants() {
    let mut expected = vec![
        ("SL_INPUT_TYPE_USB".to_string(), ffi::INPUT_TYPE_USB),
        ("SL_FLIP_MODE_OFF".into(), ffi::FLIP_MODE_OFF),
        ("SL_FLIP_MODE_ON".into(), 1),
        ("SL_DEPTH_MODE_NONE".into(), ffi::DEPTH_MODE_NONE),
        ("SL_UNIT_METER".into(), ffi::UNIT_METER),
        ("SL_COORDINATE_SYSTEM_IMAGE".into(), ffi::COORDINATE_SYSTEM_IMAGE),
        ("SL_REFERENCE_FRAME_CAMERA".into(), ffi::REFERENCE_FRAME_CAMERA),
        ("SL_VIEW_LEFT".into(), ffi::VIEW_LEFT),
        ("SL_MEM_CPU".into(), ffi::MEM_CPU),
        ("SL_ERROR_CODE_SUCCESS".into(), ffi::SUCCESS),
    ];
    expected.extend(ffi::RESOLUTIONS.map(|(name, value)| (format!("SL_RESOLUTION_{name}"), value)));
    expected.extend(
        [
            ("BRIGHTNESS", VideoSetting::Brightness),
            ("CONTRAST", VideoSetting::Contrast),
            ("HUE", VideoSetting::Hue),
            ("SATURATION", VideoSetting::Saturation),
            ("SHARPNESS", VideoSetting::Sharpness),
            ("GAMMA", VideoSetting::Gamma),
            ("GAIN", VideoSetting::Gain),
            ("EXPOSURE", VideoSetting::Exposure),
            ("AEC_AGC", VideoSetting::AecAgc),
            ("WHITEBALANCE_TEMPERATURE", VideoSetting::WhitebalanceTemperature),
            ("WHITEBALANCE_AUTO", VideoSetting::WhitebalanceAuto),
        ]
        .map(|(name, setting)| (format!("SL_VIDEO_SETTINGS_{name}"), setting as i32)),
    );
    for (release, layout) in golden() {
        assert_eq!(layout["constants"].as_object().unwrap().len(), expected.len(), "{release}: constant count");
        for (name, value) in &expected {
            assert_eq!(layout["constants"][name].as_i64(), Some(i64::from(*value)), "{release} {name}");
        }
    }
}

#[test]
fn sdk_versions() {
    assert!(ffi::is_supported_sdk("5.0.5"));
    assert!(ffi::is_supported_sdk("5.2"));
    assert!(!ffi::is_supported_sdk("4.2.5"));
    assert!(!ffi::is_supported_sdk("5.4.1"));
    assert!(!ffi::is_supported_sdk("5"));
}
