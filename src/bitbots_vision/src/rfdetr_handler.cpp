#include <algorithm>
#include <bitbots_vision/rfdetr_handler.hpp>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <string>

namespace bitbots_vision {

namespace {
// Allows forcing CPU-only inference at runtime (no rebuild needed), e.g. for
// dev-machine debugging or to work around a flaky/unavailable GPU EP on the robot.
bool cpu_fallback_forced() {
  const char* val = std::getenv("BITBOTS_VISION_FORCE_CPU");
  return val != nullptr && std::string(val) != "0" && std::string(val) != "";
}

constexpr int kMaxWebGpuVerificationAttempts = 16;
constexpr float kWebGpuProbeTolerance = 1e-4f;
}  // namespace

std::vector<float> make_verification_probe_input(int64_t channels, int64_t height, int64_t width) {
  if (channels <= 0 || height <= 0 || width <= 0) {
    return {};
  }
  const size_t plane = static_cast<size_t>(height) * static_cast<size_t>(width);
  std::vector<float> data(static_cast<size_t>(channels) * plane);
  for (int64_t c = 0; c < channels; ++c) {
    const size_t c_offset = static_cast<size_t>(c) * plane;
    for (int64_t y = 0; y < height; ++y) {
      const size_t row_offset = c_offset + static_cast<size_t>(y) * static_cast<size_t>(width);
      for (int64_t x = 0; x < width; ++x) {
        data[row_offset + static_cast<size_t>(x)] =
            std::sin(0.05f * static_cast<float>(x) + 0.03f * static_cast<float>(y) + static_cast<float>(c));
      }
    }
  }
  return data;
}

bool probe_outputs_match(const std::vector<std::vector<float>>& a, const std::vector<std::vector<float>>& b,
                         float tolerance) {
  if (a.empty() || a.size() != b.size()) {
    return false;
  }
  for (size_t k = 0; k < a.size(); ++k) {
    if (a[k].empty() || a[k].size() != b[k].size()) {
      return false;
    }
    for (size_t i = 0; i < a[k].size(); ++i) {
      if (!std::isfinite(a[k][i]) || !std::isfinite(b[k][i])) {
        return false;
      }
      if (std::fabs(a[k][i] - b[k][i]) > tolerance) {
        return false;
      }
    }
  }
  return true;
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------

RfdetrHandler::RfdetrHandler(const std::string& model_path, const ModelConfig& model_config, const RfdetrConfig& cfg,
                             const rclcpp::Logger& logger)
    : env_(ORT_LOGGING_LEVEL_WARNING, "bitbots_vision"), cfg_(cfg), logger_(logger) {
  det_class_names_ = model_config.detection_classes();

  init_session(model_path);
}

// ---------------------------------------------------------------------------
// init_session – builds the ONNX session with provider fallback chain
// ---------------------------------------------------------------------------

Ort::SessionOptions RfdetrHandler::build_session_options(bool force_cpu, bool verbose_log, bool* webgpu_primary) const {
  Ort::SessionOptions session_options;
  session_options.SetIntraOpNumThreads(1);
  session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  // Disable worker thread spinning to avoid burning CPU cores between frames
  session_options.AddConfigEntry("session.intra_op.allow_spinning", "0");
  session_options.AddConfigEntry("session.inter_op.allow_spinning", "0");

  // Register execution providers in priority order.
  // Ort::GetAvailableProviders() returns providers compiled into this ORT build.
  // CUDA and TensorRT require typed registration APIs; other providers use the generic API.
  const auto available = Ort::GetAvailableProviders();
  auto has_ep = [&](const std::string& name) {
    return std::find(available.begin(), available.end(), name) != available.end();
  };

  bool higher_priority_gpu = false;
  bool webgpu_registered = false;

  if (force_cpu) {
    if (verbose_log) {
      RCLCPP_WARN(logger_, "Skipping all GPU execution providers, using CPU only");
    }
  } else {
    // TRT and CUDA use typed registration APIs and dynamically load their provider shared
    // libraries at registration time. Wrap in try/catch so a missing system library
    // (e.g. libcublasLt.so) causes graceful fallback rather than a crash.
    if (has_ep("TensorrtExecutionProvider")) {
      try {
        OrtTensorRTProviderOptions trt_opts{};
        session_options.AppendExecutionProvider_TensorRT(trt_opts);
        higher_priority_gpu = true;
        if (verbose_log) {
          RCLCPP_INFO(logger_, "ONNX Runtime: registered TensorrtExecutionProvider");
        }
      } catch (const Ort::Exception& e) {
        if (verbose_log) {
          RCLCPP_WARN(logger_, "TensorrtExecutionProvider unavailable: %s", e.what());
        }
      }
    }

    if (has_ep("CUDAExecutionProvider")) {
      try {
        OrtCUDAProviderOptions cuda_opts{};
        session_options.AppendExecutionProvider_CUDA(cuda_opts);
        higher_priority_gpu = true;
        if (verbose_log) {
          RCLCPP_INFO(logger_, "ONNX Runtime: registered CUDAExecutionProvider");
        }
      } catch (const Ort::Exception& e) {
        if (verbose_log) {
          RCLCPP_WARN(logger_, "CUDAExecutionProvider unavailable: %s", e.what());
        }
      }
    }

    if (has_ep("WebGpuExecutionProvider")) {
      try {
        session_options.AppendExecutionProvider("WebGPU", {});
        webgpu_registered = true;
        if (verbose_log) {
          RCLCPP_INFO(logger_, "ONNX Runtime: registered WebGpuExecutionProvider");
        }
      } catch (const Ort::Exception& e) {
        if (verbose_log) {
          RCLCPP_WARN(logger_, "WebGpuExecutionProvider unavailable: %s", e.what());
        }
      }
    }
  }

  if (webgpu_primary != nullptr) {
    *webgpu_primary = !higher_priority_gpu && webgpu_registered;
  }

  if (verbose_log) {
    // List available providers for debugging
    RCLCPP_INFO(logger_, "Available ONNX Runtime execution providers:");
    for (const auto& ep : available) {
      RCLCPP_INFO(logger_, "  %s", ep.c_str());
    }
  }

  // CPU is always the implicit fallback — no explicit registration needed.
  return session_options;
}

std::vector<std::vector<float>> RfdetrHandler::run_verification_probe(const std::vector<float>& probe_input) const {
  auto memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  std::vector<int64_t> shape = input_shape_;
  Ort::Value input_tensor = Ort::Value::CreateTensor<float>(memory_info, const_cast<float*>(probe_input.data()),
                                                            probe_input.size(), shape.data(), shape.size());

  const char* input_name_cstr = input_name_.c_str();
  std::vector<const char*> out_name_cstrs;
  out_name_cstrs.reserve(output_names_.size());
  for (const auto& n : output_names_) {
    out_name_cstrs.push_back(n.c_str());
  }

  auto outputs = session_->Run(Ort::RunOptions{nullptr}, &input_name_cstr, &input_tensor, 1, out_name_cstrs.data(),
                               out_name_cstrs.size());

  std::vector<int> checked_indices = {dets_idx_, labels_idx_};
  if (line_mask_idx_ >= 0) {
    checked_indices.push_back(line_mask_idx_);
  }

  std::vector<std::vector<float>> snapshot;
  snapshot.reserve(checked_indices.size());
  for (int idx : checked_indices) {
    const auto& tensor = outputs[static_cast<size_t>(idx)];
    const size_t count = tensor.GetTensorTypeAndShapeInfo().GetElementCount();
    const float* data = tensor.GetTensorData<float>();
    snapshot.emplace_back(data, data + count);
  }
  return snapshot;
}

bool RfdetrHandler::verify_webgpu_session(const std::string& onnx_file) {
  // WebGPU/Dawn on some NVIDIA drivers can silently corrupt model weights
  // during session initialization, leaving the session deterministically
  // broken for its entire lifetime. Verify by requiring two independently
  // initialized sessions to produce matching outputs on a fixed synthetic
  // probe input, releasing the previous session before creating the next so
  // VRAM usage stays bounded to a single session.
  const auto probe_input = make_verification_probe_input(input_shape_[1], input_shape_[2], input_shape_[3]);
  std::vector<std::vector<std::vector<float>>> seen_outputs;

  try {
    seen_outputs.push_back(run_verification_probe(probe_input));
  } catch (const Ort::Exception& e) {
    RCLCPP_ERROR(logger_,
                 "\n========================================================================\n"
                 "ERROR: WebGPU session verification probe FAILED on initial session!\n"
                 "  Reason: %s\n"
                 "  Retrying session creation (known ORT WebGPU/Dawn driver issue).\n"
                 "========================================================================",
                 e.what());
  }

  for (int attempt = 2; attempt <= kMaxWebGpuVerificationAttempts; ++attempt) {
    session_.reset();
    try {
      Ort::SessionOptions retry_options = build_session_options(/*force_cpu=*/false, /*verbose_log=*/false);
      session_ = std::make_unique<Ort::Session>(env_, onnx_file.c_str(), retry_options);
      auto outputs = run_verification_probe(probe_input);

      const bool matched = std::any_of(seen_outputs.begin(), seen_outputs.end(), [&](const auto& prev) {
        return probe_outputs_match(outputs, prev, kWebGpuProbeTolerance);
      });
      if (matched) {
        if (attempt == 2 && seen_outputs.size() == 1) {
          RCLCPP_INFO(logger_, "WebGPU session startup verification passed");
        } else {
          RCLCPP_ERROR(logger_,
                       "\n========================================================================\n"
                       "ERROR: WebGPU session corruption was detected on startup!\n"
                       "  Discarded %d corrupted/failed session(s) before recovering on attempt %d/%d.\n"
                       "  Vision is running on a verified WebGPU session, but the underlying\n"
                       "  ORT WebGPU/Dawn driver bug is active on this machine.\n"
                       "========================================================================",
                       attempt - 2, attempt, kMaxWebGpuVerificationAttempts);
        }
        return true;
      }

      RCLCPP_ERROR(logger_,
                   "\n========================================================================\n"
                   "ERROR: WebGPU session verification FAILED (probe mismatch on attempt %d/%d)!\n"
                   "  Independently initialized WebGPU sessions produced different outputs,\n"
                   "  indicating silent GPU weight corruption during session creation.\n"
                   "  Discarding session and retrying...\n"
                   "========================================================================",
                   attempt, kMaxWebGpuVerificationAttempts);
      seen_outputs.push_back(std::move(outputs));
    } catch (const Ort::Exception& e) {
      RCLCPP_ERROR(logger_,
                   "\n========================================================================\n"
                   "ERROR: WebGPU session verification attempt %d/%d FAILED with exception!\n"
                   "  Reason: %s\n"
                   "  Discarding session and retrying...\n"
                   "========================================================================",
                   attempt, kMaxWebGpuVerificationAttempts, e.what());
      session_.reset();
    }
  }

  RCLCPP_ERROR(logger_,
               "\n========================================================================\n"
               "ERROR: WebGPU session startup verification FAILED after %d attempts!\n"
               "  Falling back to CPU-only inference (DEGRADED PERFORMANCE).\n"
               "========================================================================",
               kMaxWebGpuVerificationAttempts);
  return false;
}

void RfdetrHandler::init_session(const std::string& model_path) {
  const std::string onnx_file = model_path + "/onnx/rfdetr.onnx";
  if (!std::filesystem::exists(onnx_file)) {
    throw std::runtime_error("ONNX model file not found: " + onnx_file);
  }

  const bool force_cpu = cpu_fallback_forced();
  if (force_cpu) {
    RCLCPP_WARN(logger_, "BITBOTS_VISION_FORCE_CPU is set — forcing CPU-only inference");
  }

  bool webgpu_primary = false;
  RCLCPP_INFO(logger_, "Loading ONNX model: %s", onnx_file.c_str());
  try {
    Ort::SessionOptions session_options = build_session_options(force_cpu, /*verbose_log=*/true, &webgpu_primary);
    session_ = std::make_unique<Ort::Session>(env_, onnx_file.c_str(), session_options);
  } catch (const Ort::Exception& e) {
    if (force_cpu) {
      throw;  // Already CPU-only — nothing left to fall back to.
    }
    // A registered GPU EP can fail not just at registration time but also
    // later, when ORT actually compiles the graph for it during session
    // creation (e.g. a WebGPU shader requiring f16 on a device without f16
    // support). That failure throws out of the Session constructor itself,
    // so it has to be caught here rather than around AppendExecutionProvider.
    RCLCPP_ERROR(logger_, "Session creation with GPU execution providers failed (%s) — retrying CPU-only", e.what());
    webgpu_primary = false;
    Ort::SessionOptions cpu_only_options = build_session_options(/*force_cpu=*/true, /*verbose_log=*/true);
    session_ = std::make_unique<Ort::Session>(env_, onnx_file.c_str(), cpu_only_options);
  }

  // ---- Introspect model I/O ----
  Ort::AllocatorWithDefaultOptions allocator;

  // Input
  auto in_name_ptr = session_->GetInputNameAllocated(0, allocator);
  input_name_ = std::string(in_name_ptr.get());
  input_shape_ = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
  // Expected shape: [1, 3, H_net, W_net], fixed at 384x384 for the current RF-DETR export.
  if (const auto error = processing::check_input_shape(input_shape_)) {
    throw std::runtime_error("RF-DETR model " + *error);
  }
  // Preprocessing resizes to the network resolution, so it must be fixed.
  if (input_shape_[2] <= 0 || input_shape_[3] <= 0) {
    throw std::runtime_error("RF-DETR model input height and width must be static");
  }
  input_shape_[0] = 1;  // a dynamic batch dimension is run with batch size 1
  if (input_shape_[2] != 384 || input_shape_[3] != 384) {
    RCLCPP_WARN(logger_, "RF-DETR model input is %lldx%lld, expected 384x384 — proceeding anyway",
                static_cast<long long>(input_shape_[2]), static_cast<long long>(input_shape_[3]));
  }

  // Outputs — resolved by name (not position), since the output set/order
  // can vary between model exports (e.g. an older export without a
  // "line_mask" output).
  const size_t num_outputs = session_->GetOutputCount();
  for (size_t i = 0; i < num_outputs; ++i) {
    auto out_name_ptr = session_->GetOutputNameAllocated(i, allocator);
    output_names_.emplace_back(out_name_ptr.get());
    if (output_names_.back() == "dets") {
      dets_idx_ = static_cast<int>(i);
    } else if (output_names_.back() == "labels") {
      labels_idx_ = static_cast<int>(i);
    } else if (output_names_.back() == "line_mask") {
      line_mask_idx_ = static_cast<int>(i);
    }
  }

  if (dets_idx_ < 0 || labels_idx_ < 0) {
    throw std::runtime_error("RF-DETR model is missing a required 'dets' or 'labels' output");
  }
  if (line_mask_idx_ < 0) {
    RCLCPP_WARN(logger_, "RF-DETR model has no 'line_mask' output — line segmentation will be empty");
  }

  // Reject models that violate the output contract up front. Dynamic
  // dimensions are checked again against the actual outputs per inference.
  const auto output_shape = [this](int idx) {
    return session_->GetOutputTypeInfo(static_cast<size_t>(idx)).GetTensorTypeAndShapeInfo().GetShape();
  };
  if (const auto error =
          processing::check_detection_output_shapes(output_shape(dets_idx_), output_shape(labels_idx_))) {
    throw std::runtime_error("RF-DETR model " + *error);
  }
  if (line_mask_idx_ >= 0) {
    if (const auto error = processing::check_line_mask_output_shape(output_shape(line_mask_idx_))) {
      throw std::runtime_error("RF-DETR model " + *error);
    }
  }

  if (webgpu_primary && !verify_webgpu_session(onnx_file)) {
    session_.reset();
    Ort::SessionOptions cpu_only_options = build_session_options(/*force_cpu=*/true, /*verbose_log=*/false);
    session_ = std::make_unique<Ort::Session>(env_, onnx_file.c_str(), cpu_only_options);
  }

  RCLCPP_INFO(logger_, "Model loaded – input '%s' [1, 3, %lld, %lld], %zu outputs (line_mask: %s)", input_name_.c_str(),
              static_cast<long long>(input_shape_[2]), static_cast<long long>(input_shape_[3]), num_outputs,
              line_mask_idx_ >= 0 ? "yes" : "no");
}

// ---------------------------------------------------------------------------
// Public interface
// ---------------------------------------------------------------------------

void RfdetrHandler::reconfigure(const RfdetrConfig& cfg) { cfg_ = cfg; }

void RfdetrHandler::set_image(const cv::Mat& bgr_image) {
  det_results_.clear();
  line_mask_result_ = cv::Mat();
  preprocess(bgr_image, false);
  prediction_is_fresh_ = false;
}

void RfdetrHandler::set_rgb_image(const cv::Mat& rgb_image) {
  det_results_.clear();
  line_mask_result_ = cv::Mat();
  preprocess(rgb_image, true);
  prediction_is_fresh_ = false;
}

void RfdetrHandler::predict() {
  if (prediction_is_fresh_) {
    return;
  }
  run_inference();
  prediction_is_fresh_ = true;
}

std::vector<Candidate> RfdetrHandler::get_detection_candidates_for(const std::string& class_name) {
  predict();
  auto it = det_results_.find(class_name);
  return (it != det_results_.end()) ? it->second : std::vector<Candidate>{};
}

cv::Mat RfdetrHandler::get_line_mask() {
  predict();
  return line_mask_result_;
}

const std::vector<std::string>& RfdetrHandler::detection_class_names() const { return det_class_names_; }

// ---------------------------------------------------------------------------
// Preprocessing  (BGR uint8 → RGB float32, direct resize, CHW)
// ---------------------------------------------------------------------------

void RfdetrHandler::preprocess(const cv::Mat& image, bool is_rgb) {
  orig_h_ = image.rows;
  orig_w_ = image.cols;

  const int net_h = static_cast<int>(input_shape_[2]);
  const int net_w = static_cast<int>(input_shape_[3]);
  input_data_ = processing::preprocess_image_rfdetr(image, net_h, net_w, is_rgb);
  input_shape_[0] = 1;  // batch dimension is always 1
}

// ---------------------------------------------------------------------------
// Inference
// ---------------------------------------------------------------------------

void RfdetrHandler::run_inference() {
  auto memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);

  Ort::Value input_tensor = Ort::Value::CreateTensor<float>(memory_info, input_data_.data(), input_data_.size(),
                                                            input_shape_.data(), input_shape_.size());

  const char* input_name_cstr = input_name_.c_str();
  std::vector<const char*> out_name_cstrs;
  for (const auto& n : output_names_) {
    out_name_cstrs.push_back(n.c_str());
  }

  auto outputs = session_->Run(Ort::RunOptions{nullptr}, &input_name_cstr, &input_tensor, 1, out_name_cstrs.data(),
                               out_name_cstrs.size());

  const auto& dets_out = outputs[static_cast<size_t>(dets_idx_)];
  const auto& labels_out = outputs[static_cast<size_t>(labels_idx_)];

  const auto dets_shape = dets_out.GetTensorTypeAndShapeInfo().GetShape();
  const auto labels_shape = labels_out.GetTensorTypeAndShapeInfo().GetShape();
  // The postprocessing indexes the raw buffers with sizes taken from these
  // shapes, so a mismatch would read out of bounds. Drop this frame instead.
  if (const auto error = processing::check_detection_output_shapes(dets_shape, labels_shape)) {
    RCLCPP_ERROR_THROTTLE(logger_, throttle_clock_, 5000, "Skipping frame: RF-DETR %s", error->c_str());
    return;
  }

  const int64_t num_dets = dets_shape[1];
  const int64_t num_classes = labels_shape[2];

  det_results_ = processing::postprocess_detections_rfdetr(
      dets_out.GetTensorData<float>(), labels_out.GetTensorData<float>(), num_dets, num_classes, det_class_names_,
      cfg_.class_conf_thresholds, cfg_.default_conf_threshold, orig_h_, orig_w_);

  if (line_mask_idx_ >= 0) {
    const auto& line_mask_out = outputs[static_cast<size_t>(line_mask_idx_)];
    const auto line_mask_shape = line_mask_out.GetTensorTypeAndShapeInfo().GetShape();
    if (const auto error = processing::check_line_mask_output_shape(line_mask_shape)) {
      RCLCPP_ERROR_THROTTLE(logger_, throttle_clock_, 5000, "Skipping line mask: RF-DETR %s", error->c_str());
    } else {
      const int mask_h = static_cast<int>(line_mask_shape[2]);
      const int mask_w = static_cast<int>(line_mask_shape[3]);
      line_mask_result_ = processing::postprocess_line_mask_rfdetr(line_mask_out.GetTensorData<float>(), mask_h, mask_w,
                                                                   cfg_.line_mask_threshold, orig_h_, orig_w_);
    }
  }
}

}  // namespace bitbots_vision
