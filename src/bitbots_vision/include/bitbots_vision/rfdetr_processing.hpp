#pragma once

#include <array>
#include <bitbots_vision/candidate.hpp>
#include <bitbots_vision/image_view.hpp>
#include <cstdint>
#include <opencv2/core.hpp>
#include <string>
#include <unordered_map>
#include <vector>

/// Pure preprocessing / postprocessing functions for RF-DETR inference.
///
/// Extracted as standalone free functions so they can be unit-tested
/// without a model. Mirrors the reference Python implementation
/// (rf-detr-webgpu/demo.py) exactly.
namespace bitbots_vision::processing {

// ---------------------------------------------------------------------------
// Preprocessing
// ---------------------------------------------------------------------------

/// Resizes an image to a square with bilinear interpolation and without antialiasing.
///
/// This is the same calculation as in preprocess.comp, and as cv::resize on x86. The latter is less accurate on ARM,
/// and even tiny differences have a measurable influence on the network, so the results would depend on the platform.
void resize_bilinear(const ImageView& image, int size, cv::Mat& result);

/// Converts images to patches on the CPU. The Vulkan engine does the same on the GPU, see preprocess.comp.
///
///   1. Direct resize to the size of the network input — NOT aspect-ratio preserving, no padding. Normalized box
///      coordinates from the model survive this independent-per-axis resize, so postprocessing can decode boxes
///      directly against the original image dimensions.
///   2. Convert to RGB, normalise to [0, 1]
///   3. ImageNet standardisation: (x - mean) / std per RGB channel
///   4. Split the image into windows, and the windows into patches
class PatchPreprocessor {
 public:
  /// @param image_size  Width and height of the network input
  /// @param patch_size  Width and height of a patch
  /// @param windows     Number of windows per axis
  PatchPreprocessor(int image_size, int patch_size, int windows);

  /// @param image Input image
  /// @param rows  Matrix of half precision floats. Every window consists of a row for the class token, which is not
  ///              modified, and a row for each of its patches. A patch is stored like a small RGB image.
  void write_patches(const ImageView& image, uint16_t* rows);

 private:
  int image_size_;
  int patch_size_;
  int windows_;
  /// Normalized half precision value for every channel (RGB) and pixel value
  std::array<std::array<uint16_t, 256>, 3> lookup_;
  cv::Mat resized_;
};

// ---------------------------------------------------------------------------
// Detection postprocessing
// ---------------------------------------------------------------------------

/// Postprocess raw RF-DETR detection output. RF-DETR is NMS-free (a fixed
/// number of object queries, used as-is), so unlike YOEO there is no NMS
/// step here.
///
/// The confidence threshold is per-class: different classes (e.g. ball vs.
/// robot) benefit from different cutoffs, since RF-DETR's raw NMS-free
/// output otherwise includes many overlapping low-confidence duplicate boxes
/// per real object. Classes not present in `class_conf_thresholds` fall back
/// to `default_conf_thresh`.
///
/// @param dets                  Pointer to [num_dets, 4] normalized (cx, cy, w, h)
/// @param logits                Pointer to [num_dets, num_classes] raw logits
/// @param num_dets              Number of object queries (e.g. 300)
/// @param num_classes           Number of classes (index == class id)
/// @param class_names           Detection class names (index == class id)
/// @param class_conf_thresholds Per-class-name softmax-confidence thresholds
/// @param default_conf_thresh   Threshold used for any class not in `class_conf_thresholds`
/// @param orig_h                Original image height (pixels)
/// @param orig_w                Original image width (pixels)
/// @return                       Map of class_name -> kept Candidates
std::unordered_map<std::string, std::vector<Candidate>> postprocess_detections_rfdetr(
    const float* dets, const float* logits, int64_t num_dets, int64_t num_classes,
    const std::vector<std::string>& class_names, const std::unordered_map<std::string, float>& class_conf_thresholds,
    float default_conf_thresh, int orig_h, int orig_w);

// ---------------------------------------------------------------------------
// Line-mask postprocessing
// ---------------------------------------------------------------------------

/// Decode RF-DETR's learned line-segmentation head output: sigmoid over the
/// raw logits, resize to the original image resolution, then threshold.
///
/// @param line_mask_logits  Pointer to [mask_h, mask_w] raw logits (single batch/channel)
/// @param mask_h            Segmentation output height (e.g. 96)
/// @param mask_w            Segmentation output width (e.g. 96)
/// @param threshold         Post-sigmoid probability threshold to keep a pixel
/// @param orig_h            Original image height (pixels)
/// @param orig_w            Original image width (pixels)
/// @return                  CV_8UC1 binary mask (0 / 255) at original image resolution
cv::Mat postprocess_line_mask_rfdetr(const float* line_mask_logits, int mask_h, int mask_w, float threshold, int orig_h,
                                     int orig_w);

// ---------------------------------------------------------------------------
// Candidate suppression
// ---------------------------------------------------------------------------

/// Paint out (set to 0) the regions covered by the given candidates, each
/// inflated by `margin_px` on all sides and clamped to the mask bounds.
/// Modifies `mask` in place.
void suppress_candidates(cv::Mat& mask, const std::vector<Candidate>& candidates, int margin_px);

}  // namespace bitbots_vision::processing
