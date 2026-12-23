#pragma once

#include <bitbots_vision/candidate.hpp>
#include <bitbots_vision/image_view.hpp>
#include <bitbots_vision/rfdetr_config.hpp>
#include <bitbots_vision/rfdetr_engine.hpp>
#include <bitbots_vision/rfdetr_model.hpp>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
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
  ///
  /// @param memory  Avoids a copy of the image if the device is able to access this memory. The image must not be
  /// modified
  ///                before predict() returned. The memory is owned until the next image is set.
  void set_image(const ImageView& image, const ImageMemory& memory = {});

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
  /// Whether the device was able to use the provided memory of the previous image, to report changes
  std::optional<bool> uses_image_memory_;

  int orig_h_{0};
  int orig_w_{0};
  bool prediction_is_fresh_{true};
  bool prediction_is_valid_{false};

  // Cached results
  std::unordered_map<std::string, std::vector<Candidate>> det_results_;
  cv::Mat line_mask_result_;
};

}  // namespace bitbots_vision
