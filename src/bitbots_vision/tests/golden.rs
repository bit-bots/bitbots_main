//! The bilinear resize compared to OpenCV (reference data from tests/golden/generate.py)

use bitbots_vision::image::{BgrImage, resize_bgr_linear, resize_f32_linear};

#[test]
fn resize_matches_opencv() {
    let golden: serde_json::Value = serde_json::from_str(include_str!("golden/resize.json")).unwrap();
    for case in golden["cases"].as_array().unwrap() {
        let dims = |k: &str| (case[k][0].as_u64().unwrap() as usize, case[k][1].as_u64().unwrap() as usize);
        let ((sw, sh), (dw, dh)) = (dims("src"), dims("dst"));
        let nums = |k: &str| case[k].as_array().unwrap().iter().map(|v| v.as_f64().unwrap()).collect::<Vec<_>>();
        let (input, expected) = (nums("input"), nums("output"));
        if case["kind"] == "bgr" {
            let src = BgrImage { width: sw, height: sh, data: input.iter().map(|&v| v as u8).collect() };
            let out = resize_bgr_linear(&src, dw, dh);
            let max_diff = out.data.iter().zip(&expected).map(|(a, b)| (*a as f64 - b).abs()).fold(0.0, f64::max);
            assert!(max_diff <= 1.0, "{sw}x{sh} -> {dw}x{dh}: max difference {max_diff}");
        } else {
            let src: Vec<f32> = input.iter().map(|&v| v as f32).collect();
            let out = resize_f32_linear(&src, sw, sh, dw, dh);
            let max_diff = out.iter().zip(&expected).map(|(a, b)| (*a as f64 - b).abs()).fold(0.0, f64::max);
            assert!(max_diff < 1e-5, "{sw}x{sh} -> {dw}x{dh}: max difference {max_diff}");
        }
    }
}
