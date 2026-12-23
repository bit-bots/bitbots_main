#pragma once

#include <bitbots_vision/candidate.hpp>
#include <bitbots_vision/rfdetr_config.hpp>
#include <bitbots_vision/rfdetr_handler_interface.hpp>
#include <filesystem>
#include <opencv2/core.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace bitbots_vision {

/// Ground-truth fixture for the startup vision sanity check: a real soccer
/// image, its binary field-line segmentation mask, and expected object boxes.
struct SanityCheckGroundTruth {
  cv::Mat bgr_image;
  cv::Mat line_mask;  ///< Binary CV_8UC1 (0/255) mask, optional if empty.
  std::unordered_map<std::string, std::vector<Candidate>> detections;

  /// Load ground_truth.yaml plus its referenced image and optional line mask
  /// from `fixture_dir`. Throws std::runtime_error on missing/malformed files.
  static SanityCheckGroundTruth load_from(const std::filesystem::path& fixture_dir);
};

/// Configuration for the startup sanity check.
struct SanityCheckConfig {
  /// Fixed inference thresholds used during the check so runtime parameter
  /// overrides (e.g. disabling goalposts) do not weaken startup verification.
  /// Chosen in the model's normal softmax operating regime (real detections are
  /// well above these thresholds, while background queries stay below).
  RfdetrConfig inference_config = [] {
    RfdetrConfig cfg;
    cfg.class_conf_thresholds = {
        {"ball", 0.95f},
        {"robot", 0.90f},
        {"goalpost", 0.95f},
    };
    cfg.default_conf_threshold = 0.95f;
    cfg.line_mask_threshold = 0.5f;
    return cfg;
  }();

  // --- Ground-truth approximate bounds (tolerant to model updates) ---
  float gt_min_box_iou{0.5f};
  int gt_max_extra_detections_per_class{2};
  float gt_min_line_mask_dice{0.5f};

  // --- CPU-vs-runner equivalence bounds ---
  /// When true, requires exact postprocessed identity (zero box pixel delta,
  /// zero rating delta, zero flipped line-mask pixels) against the CPU
  /// reference. Otherwise uses the tight tolerances below to allow expected
  /// FP32/FP16 backend rounding while catching corrupted GPU sessions.
  bool require_bit_exact_cpu_match{false};
  int max_cpu_box_px_diff{4};
  float min_cpu_box_iou{0.90f};
  float max_cpu_rating_diff{0.05f};
  float min_cpu_line_mask_iou{0.95f};
  float max_cpu_line_mask_diff_fraction{0.005f};
};

/// Captured outputs of a single inference runner on the sanity-check image.
struct SanityCheckSnapshot {
  std::unordered_map<std::string, std::vector<Candidate>> detections;
  cv::Mat line_mask;
};

/// Structured outcome of a startup sanity check, including measured metrics
/// and human-readable failure descriptions.
struct SanityCheckReport {
  bool ok{false};
  bool ground_truth_ok{false};
  bool cpu_equivalence_checked{false};
  bool cpu_equivalence_ok{false};
  bool cpu_bit_exact{false};

  float min_gt_box_iou{0.f};
  float gt_line_mask_dice{0.f};

  int max_cpu_box_px_diff{0};
  float min_cpu_box_iou{1.f};
  float max_cpu_rating_diff{0.f};
  int cpu_line_mask_diff_px{0};
  float cpu_line_mask_iou{1.f};

  std::vector<std::string> failures;

  std::string summary() const;
};

/// Intersection-over-Union of two bounding boxes in [0, 1].
float box_iou(const Candidate& a, const Candidate& b);

/// Dice coefficient (2*|A∩B| / (|A|+|B|)) of two non-zero binary masks.
/// Returns 1.0 when both masks are empty, 0.0 on size mismatch or one empty.
float mask_dice(const cv::Mat& a, const cv::Mat& b);

/// IoU (|A∩B| / |A∪B|) of two non-zero binary masks.
/// Returns 1.0 when both masks are empty, 0.0 on size mismatch or one empty.
float mask_iou(const cv::Mat& a, const cv::Mat& b);

/// Run `handler` on `bgr_image` using `eval_cfg`, capture sorted detections
/// for `classes` plus the line mask, and restore `restore_cfg` before returning
/// (even if inference throws).
SanityCheckSnapshot capture_sanity_snapshot(RfdetrHandlerInterface& handler, const cv::Mat& bgr_image,
                                            const std::vector<std::string>& classes, const RfdetrConfig& eval_cfg,
                                            const RfdetrConfig& restore_cfg);

/// Evaluate an active runner snapshot against ground truth and (optionally) a
/// CPU reference snapshot.
SanityCheckReport evaluate_sanity_check(const SanityCheckGroundTruth& gt, const SanityCheckSnapshot& active,
                                        const std::optional<SanityCheckSnapshot>& cpu_ref,
                                        const SanityCheckConfig& cfg = {});

/// Runner-agnostic entry point: runs `active_handler` (and optionally
/// `cpu_reference_handler`) on `gt.bgr_image` and evaluates the results.
SanityCheckReport run_startup_sanity_check(RfdetrHandlerInterface& active_handler,
                                           RfdetrHandlerInterface* cpu_reference_handler,
                                           const SanityCheckGroundTruth& gt, const RfdetrConfig& restore_cfg,
                                           const SanityCheckConfig& cfg = {});

}  // namespace bitbots_vision
