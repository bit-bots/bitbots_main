#pragma once

#include <bitbots_vision/candidate.hpp>
#include <bitbots_vision/rfdetr_config.hpp>
#include <bitbots_vision/rfdetr_engine.hpp>
#include <bitbots_vision/rfdetr_model.hpp>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <memory>
#include <opencv2/core.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace bitbots_vision {

/// Runs the RF-DETR model on images and provides the detections of the most recent one.
///
/// The device is selected automatically, unless the environment variable BITBOTS_VISION_DEVICE contains the name of a
/// ggml device (e.g. "CPU" or "Vulkan0").
class RfdetrHandler {
 public:
  /// @param model_path  GGUF file, or a directory that contains it with its default name
  RfdetrHandler(const std::string& model_path, const RfdetrConfig& cfg, const rclcpp::Logger& logger);

  /// Update thresholds without reloading the model.
  void reconfigure(const RfdetrConfig& cfg);

  /// Set the image to be processed by the next call to predict().
  /// The image must be in BGR8 format (as delivered by cv_bridge).
  void set_image(const cv::Mat& bgr_image);

  /// Run the network on the current image (no-op if already up to date).
  /// Returns false if this failed, so there are no results for this image.
  [[nodiscard]] bool predict();

  std::vector<Candidate> get_detection_candidates_for(const std::string& class_name) const;

  /// Line-segmentation mask (CV_8UC1, 0/255) at original image resolution, or an empty image if the inference failed.
  cv::Mat get_line_mask() const;

  const std::vector<std::string>& detection_class_names() const { return model_.classes; }

 private:
  RfdetrConfig cfg_;
  rclcpp::Logger logger_;
  /// Steady clock for throttling per-frame error logs, independent of sim time.
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};

  RfdetrModel model_;
  std::unique_ptr<RfdetrEngine> engine_;
  processing::PatchPreprocessor preprocessor_;

  int orig_h_{0};
  int orig_w_{0};
  bool prediction_is_fresh_{true};
  bool prediction_is_valid_{false};

  // Cached results
  std::unordered_map<std::string, std::vector<Candidate>> det_results_;
  cv::Mat line_mask_result_;
};

}  // namespace bitbots_vision
