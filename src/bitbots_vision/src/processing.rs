//! Pre- and postprocessing of the RF-DETR model (port of `rfdetr_processing.cpp` and `candidate.hpp`), without
//! ONNX Runtime so it can be tested on its own.

use std::collections::HashMap;

use crate::image::{BgrImage, MonoImage, resize_bgr_linear, resize_f32_linear};

/// A detection box in image coordinates
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Candidate {
    /// Upper left corner
    pub x1: i32,
    pub y1: i32,
    pub width: i32,
    pub height: i32,
    pub rating: f32,
}

impl Candidate {
    pub fn from_x1y1x2y2(x1: i32, y1: i32, x2: i32, y2: i32, rating: f32) -> Self {
        Self { x1: x1.min(x2), y1: y1.min(y2), width: (x2 - x1).abs(), height: (y2 - y1).abs(), rating }
    }

    pub fn center_x(&self) -> i32 {
        self.x1 + self.width / 2
    }

    pub fn center_y(&self) -> i32 {
        self.y1 + self.height / 2
    }

    pub fn x2(&self) -> i32 {
        self.x1 + self.width
    }

    pub fn y2(&self) -> i32 {
        self.y1 + self.height
    }

    pub fn radius(&self) -> i32 {
        (self.width + self.height) / 4
    }

    /// Sorted by descending rating (stable for equal ratings, which `std::sort` of the original did not guarantee)
    pub fn sort_by_rating(mut candidates: Vec<Candidate>) -> Vec<Candidate> {
        candidates.sort_by(|a, b| b.rating.total_cmp(&a.rating));
        candidates
    }

    /// Candidates with a rating above the threshold
    pub fn filter_by_rating(candidates: &[Candidate], threshold: f32) -> Vec<Candidate> {
        candidates.iter().filter(|c| c.rating > threshold).copied().collect()
    }
}

const MEAN: [f32; 3] = [0.485, 0.456, 0.406];
const STD: [f32; 3] = [0.229, 0.224, 0.225];

/// BGR image -> network input: direct resize (no padding), RGB, scaled to [0, 1], ImageNet normalized, CHW
pub fn preprocess_image_rfdetr(bgr: &BgrImage, net_h: usize, net_w: usize) -> Vec<f32> {
    let resized = resize_bgr_linear(bgr, net_w, net_h);
    let hw = net_h * net_w;
    let mut tensor = vec![0.0; 3 * hw];
    for i in 0..hw {
        let px = &resized.data[i * 3..i * 3 + 3];
        // RGB channel c is BGR channel 2 - c
        for c in 0..3 {
            let value = px[2 - c] as f32 * (1.0 / 255.0);
            tensor[c * hw + i] = (value - MEAN[c]) / STD[c];
        }
    }
    tensor
}

/// Detections per class name: softmax over the class logits, the best class must reach its confidence threshold
/// (or the default one), boxes (normalized center/size) are scaled to the original image. No NMS (RF-DETR).
#[allow(clippy::too_many_arguments)] // mirrors the original function
pub fn postprocess_detections_rfdetr(
    dets: &[f32],
    logits: &[f32],
    num_dets: usize,
    num_classes: usize,
    class_names: &[String],
    class_conf_thresholds: &HashMap<String, f32>,
    default_conf_thresh: f32,
    orig_h: usize,
    orig_w: usize,
) -> HashMap<String, Vec<Candidate>> {
    let mut result: HashMap<String, Vec<Candidate>> = HashMap::new();
    for i in 0..num_dets {
        let logit_row = &logits[i * num_classes..(i + 1) * num_classes];
        let max_logit = logit_row.iter().copied().fold(logit_row[0], f32::max);
        let mut sum_exp = 0.0f32;
        let mut best_class = 0usize;
        let mut best_exp = -1.0f32;
        for (c, logit) in logit_row.iter().enumerate() {
            let e = (logit - max_logit).exp();
            sum_exp += e;
            if e > best_exp {
                best_exp = e;
                best_class = c;
            }
        }
        let confidence = best_exp / sum_exp;
        let Some(class_name) = class_names.get(best_class) else { continue };
        let conf_thresh = class_conf_thresholds.get(class_name).copied().unwrap_or(default_conf_thresh);
        if confidence < conf_thresh {
            continue;
        }
        let b = &dets[i * 4..i * 4 + 4];
        let (cx, cy, w, h) = (b[0], b[1], b[2], b[3]);
        let x1 = (cx - w / 2.0) * orig_w as f32;
        let y1 = (cy - h / 2.0) * orig_h as f32;
        let x2 = (cx + w / 2.0) * orig_w as f32;
        let y2 = (cy + h / 2.0) * orig_h as f32;
        result
            .entry(class_name.clone())
            .or_default()
            .push(Candidate::from_x1y1x2y2(x1 as i32, y1 as i32, x2 as i32, y2 as i32, confidence));
    }
    result
}

/// Line mask logits -> sigmoid -> bilinear resize to the original image -> 255 where above the threshold
pub fn postprocess_line_mask_rfdetr(
    logits: &[f32],
    mask_h: usize,
    mask_w: usize,
    threshold: f32,
    orig_h: usize,
    orig_w: usize,
) -> MonoImage {
    let probs: Vec<f32> = logits.iter().map(|l| 1.0 / ((-l).exp() + 1.0)).collect();
    let resized = resize_f32_linear(&probs, mask_w, mask_h, orig_w, orig_h);
    MonoImage {
        width: orig_w,
        height: orig_h,
        data: resized.iter().map(|&p| if p > threshold { 255 } else { 0 }).collect(),
    }
}

/// Paints the (inflated) boxes of the candidates out of the mask
pub fn suppress_candidates(mask: &mut MonoImage, candidates: &[Candidate], margin_px: i32) {
    for c in candidates {
        let x1 = (c.x1 - margin_px).max(0);
        let y1 = (c.y1 - margin_px).max(0);
        let x2 = (c.x1 - margin_px + c.width + 2 * margin_px).min(mask.width as i32);
        let y2 = (c.y1 - margin_px + c.height + 2 * margin_px).min(mask.height as i32);
        if x2 > x1 && y2 > y1 {
            for y in y1..y2 {
                let row = y as usize * mask.width;
                mask.data[row + x1 as usize..row + x2 as usize].fill(0);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn names() -> Vec<String> {
        ["ball", "unknown", "goalpost", "robot"].iter().map(|s| s.to_string()).collect()
    }

    fn solid(width: usize, height: usize, bgr: [u8; 3]) -> BgrImage {
        BgrImage { width, height, data: bgr.repeat(width * height) }
    }

    #[test]
    fn candidate_geometry_and_sorting() {
        let c = Candidate::from_x1y1x2y2(30, 40, 10, 20, 0.5);
        assert_eq!((c.x1, c.y1, c.width, c.height, c.x2(), c.y2()), (10, 20, 20, 20, 30, 40));
        assert_eq!((c.center_x(), c.center_y(), c.radius()), (20, 30, 10));
        let sorted = Candidate::sort_by_rating(vec![
            Candidate { rating: 0.2, ..c },
            Candidate { rating: 0.9, ..c },
            Candidate { rating: 0.5, ..c },
        ]);
        assert_eq!(sorted.iter().map(|c| c.rating).collect::<Vec<_>>(), [0.9, 0.5, 0.2]);
        assert_eq!(Candidate::filter_by_rating(&sorted, 0.5).len(), 1, "strictly above the threshold");
    }

    #[test]
    fn preprocessing() {
        assert_eq!(preprocess_image_rfdetr(&solid(100, 100, [128, 64, 32]), 384, 384).len(), 3 * 384 * 384);
        // Direct resize of a non-square solid image: no padding borders
        let tensor = preprocess_image_rfdetr(&solid(200, 100, [200, 200, 200]), 32, 32);
        for c in 0..3 {
            let expected = (200.0 / 255.0 - MEAN[c]) / STD[c];
            assert!(tensor[c * 1024..(c + 1) * 1024].iter().all(|v| (v - expected).abs() < 1e-2));
        }
        // BGR (0, 128, 255) -> RGB (255, 128, 0), ImageNet normalized
        let tensor = preprocess_image_rfdetr(&solid(2, 2, [0, 128, 255]), 2, 2);
        let expected = [(1.0 - 0.485) / 0.229, (128.0 / 255.0 - 0.456) / 0.224, (0.0 - 0.406) / 0.225];
        for c in 0..3 {
            for px in 0..4 {
                assert!((tensor[c * 4 + px] - expected[c]).abs() < 1e-2);
            }
        }
    }

    fn detect(
        dets: &[f32],
        logits: &[f32],
        n: usize,
        thresholds: &[(&str, f32)],
        default: f32,
    ) -> HashMap<String, Vec<Candidate>> {
        let thresholds = thresholds.iter().map(|(k, v)| (k.to_string(), *v)).collect();
        postprocess_detections_rfdetr(dets, logits, n, 4, &names(), &thresholds, default, 416, 416)
    }

    #[test]
    fn detections() {
        assert!(detect(&[], &[], 0, &[], 0.5).is_empty());
        // Near uniform logits: confidence ~ 1/4, below the threshold
        assert!(detect(&[0.5, 0.5, 0.1, 0.1], &[0.1, 0.0, 0.0, 0.0], 1, &[], 0.9).is_empty());
        let r = detect(&[0.5, 0.5, 0.1, 0.1], &[10.0, -10.0, -10.0, -10.0], 1, &[], 0.5);
        assert_eq!((r["ball"].len(), r.contains_key("robot")), (1, false));
        // "unknown" is not special cased
        assert_eq!(detect(&[0.5, 0.5, 0.1, 0.1], &[-10.0, 10.0, -10.0, -10.0], 1, &[], 0.5)["unknown"].len(), 1);
        // No NMS: both overlapping detections are kept
        let r = detect(
            &[0.5, 0.5, 0.2, 0.2, 0.51, 0.51, 0.2, 0.2],
            &[10.0, -10.0, -10.0, -10.0, 9.0, -10.0, -10.0, -10.0],
            2,
            &[],
            0.5,
        );
        assert_eq!(r["ball"].len(), 2);
        // Confidence is the softmax of the best class
        let r = detect(&[0.5, 0.5, 0.2, 0.2], &[2.0, 0.0, 0.0, 0.0], 1, &[], 0.1);
        let expected = 1.0 / (1.0 + 3.0 * (-2.0f32).exp());
        assert!((r["ball"][0].rating - expected).abs() < 1e-4);
        // Per class thresholds (~0.968 is above the robot threshold, below the ball threshold)
        let r = detect(
            &[0.5, 0.5, 0.1, 0.1, 0.5, 0.5, 0.1, 0.1],
            &[4.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 4.5],
            2,
            &[("ball", 0.98), ("robot", 0.9)],
            0.5,
        );
        assert!(!r.contains_key("ball"));
        assert_eq!(r["robot"].len(), 1);
    }

    #[test]
    fn box_decoding_uses_the_original_image_size() {
        let thresholds = HashMap::new();
        let r = postprocess_detections_rfdetr(
            &[0.5, 0.5, 0.25, 0.5],
            &[10.0, -10.0, -10.0, -10.0],
            1,
            4,
            &names(),
            &thresholds,
            0.5,
            400,
            800,
        );
        let c = r["ball"][0];
        assert_eq!((c.x1, c.y1, c.x2(), c.y2()), (300, 100, 500, 300));
    }

    #[test]
    fn line_mask_and_suppression() {
        // Left half line pixels (high logits), right half background
        let logits: Vec<f32> = (0..4 * 4).map(|i| if i % 4 < 2 { 5.0 } else { -5.0 }).collect();
        let mut mask = postprocess_line_mask_rfdetr(&logits, 4, 4, 0.5, 8, 8);
        assert_eq!((mask.width, mask.height), (8, 8));
        assert_eq!(mask.data[0], 255);
        assert_eq!(mask.data[7], 0);
        suppress_candidates(&mut mask, &[Candidate::from_x1y1x2y2(0, 0, 2, 2, 1.0)], 1);
        assert_eq!(&mask.data[0..4], &[0, 0, 0, 255]);
        assert_eq!(mask.data[3 * 8], 255, "row below the inflated box");
        // Boxes outside of the image are ignored
        suppress_candidates(&mut mask, &[Candidate::from_x1y1x2y2(20, 20, 30, 30, 1.0)], 1);
    }
}
