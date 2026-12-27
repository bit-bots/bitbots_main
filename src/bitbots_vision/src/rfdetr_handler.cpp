#include <bitbots_vision/rfdetr_handler.hpp>
#include <cstdlib>
#include <filesystem>
#include <rclcpp/logging.hpp>

namespace bitbots_vision {

namespace {

/// Location inside of the model packages
constexpr const char* kModelFileName = "gguf/rfdetr.gguf";
constexpr int kErrorThrottleMs = 5000;

std::string resolve_model_file(const std::string& path) {
  return std::filesystem::is_directory(path) ? (std::filesystem::path(path) / kModelFileName).string() : path;
}

std::string requested_device() {
  const char* device = std::getenv("BITBOTS_VISION_DEVICE");
  return device != nullptr ? device : "";
}

}  // namespace

RfdetrHandler::RfdetrHandler(const std::string& model_path, const RfdetrConfig& cfg, const rclcpp::Logger& logger)
    : cfg_(cfg),
      logger_(logger),
      model_(resolve_model_file(model_path)),
      engine_(create_engine(model_, requested_device(), [&logger](EngineProblem problem, const std::string& message) {
        if (problem == EngineProblem::kDeviceFailed) {
          RCLCPP_ERROR(logger, "%s", message.c_str());
        } else {
          RCLCPP_WARN(logger, "%s", message.c_str());
        }
      })) {
  // The first run includes one-time costs, and it shows whether the device works at all
  engine_->set_image({cv::Mat(model_.image_size, model_.image_size, CV_8UC3, cv::Scalar::all(0)), PixelFormat::kBgr8});
  engine_->run();
  RCLCPP_INFO(logger_, "Inference device: %s", engine_->description().c_str());
}

void RfdetrHandler::reconfigure(const RfdetrConfig& cfg) { cfg_ = cfg; }

void RfdetrHandler::set_image(const ImageView& image, const ImageMemory& memory) {
  orig_h_ = image.height;
  orig_w_ = image.width;
  prediction_is_fresh_ = false;
  try {
    engine_->set_image(image, memory);
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(logger_, throttle_clock_, kErrorThrottleMs, "Could not pass the image to the device: %s",
                          e.what());
    return;  // There is no image for the engine now, so the prediction fails
  }
  if (memory.owner != nullptr && uses_image_memory_ != engine_->uses_image_memory()) {
    uses_image_memory_ = engine_->uses_image_memory();
    if (*uses_image_memory_) {
      RCLCPP_INFO(logger_, "The device reads the images directly from the memory of the messages");
    } else {
      RCLCPP_WARN(logger_, "The device can't access the memory of the messages, every image is copied");
    }
  }
}

bool RfdetrHandler::predict() {
  if (prediction_is_fresh_) {
    return prediction_is_valid_;
  }
  prediction_is_fresh_ = true;
  prediction_is_valid_ = false;
  det_results_.clear();
  line_mask_result_ = cv::Mat();
  try {
    engine_->run();
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(logger_, throttle_clock_, kErrorThrottleMs, "Dropping the results of this image: %s",
                          e.what());
    return false;
  }
  det_results_ = processing::postprocess_detections_rfdetr(
      engine_->boxes(), engine_->scores(), model_.queries, model_.class_count(), model_.classes,
      cfg_.class_conf_thresholds, cfg_.default_conf_threshold, orig_h_, orig_w_);
  line_mask_result_ = processing::postprocess_line_mask_rfdetr(engine_->mask(), model_.mask_size(), model_.mask_size(),
                                                               cfg_.line_mask_threshold, orig_h_, orig_w_);
  prediction_is_valid_ = true;
  return true;
}

std::vector<Candidate> RfdetrHandler::get_detection_candidates_for(const std::string& class_name) const {
  const auto it = det_results_.find(class_name);
  return it != det_results_.end() ? it->second : std::vector<Candidate>{};
}

cv::Mat RfdetrHandler::get_line_mask() const {
  return line_mask_result_.clone();  // The node paints into the mask
}

}  // namespace bitbots_vision
