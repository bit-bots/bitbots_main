#include <algorithm>
#include <bitbots_vision/onnx_float16_conversion.hpp>
#include <bitbots_vision/rfdetr_handler.hpp>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <rclcpp/logging.hpp>
#include <stdexcept>
#include <string>
#include <utility>

namespace bitbots_vision {

namespace {
// Allows forcing CPU-only inference at runtime (no rebuild needed), e.g. for
// dev-machine debugging or to work around a flaky/unavailable GPU EP on the robot.
bool cpu_fallback_forced() {
  const char* val = std::getenv("BITBOTS_VISION_FORCE_CPU");
  return val != nullptr && std::string(val) != "0" && std::string(val) != "";
}
}  // namespace

std::optional<std::string> load_model_as_float32(const std::string& onnx_file, const rclcpp::Logger& logger) {
  try {
    std::ifstream file(onnx_file, std::ios::binary);
    if (!file.is_open()) {
      throw std::runtime_error("cannot open " + onnx_file);
    }
    std::string model_bytes(std::filesystem::file_size(onnx_file), '\0');
    if (!file.read(model_bytes.data(), static_cast<std::streamsize>(model_bytes.size()))) {
      throw std::runtime_error("cannot read " + onnx_file);
    }
    auto float32 = onnx_rewrite::convert_float16_to_float32(model_bytes);
    if (float32.num_tensors == 0 && float32.num_types == 0) {
      RCLCPP_INFO(logger, "The model has no float16 parts, so there is no float32 version to try");
      return std::nullopt;
    }
    return std::move(float32.model);
  } catch (const std::exception& e) {
    RCLCPP_WARN(logger, "Converting the model to float32 failed: %s", e.what());
    return std::nullopt;
  }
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

Ort::SessionOptions RfdetrHandler::build_session_options() const {
  Ort::SessionOptions session_options;
  session_options.SetIntraOpNumThreads(1);
  session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  // CPU is always the implicit fallback — no explicit registration needed.
  return session_options;
}

bool RfdetrHandler::register_gpu_providers(Ort::SessionOptions& session_options) const {
  // Ort::GetAvailableProviders() returns providers compiled into this ORT build.
  // CUDA and TensorRT require typed registration APIs; other providers use the generic API.
  const auto available = Ort::GetAvailableProviders();
  auto has_ep = [&](const std::string& name) {
    return std::find(available.begin(), available.end(), name) != available.end();
  };
  bool registered = false;

  // TRT and CUDA use typed registration APIs and dynamically load their provider shared
  // libraries at registration time. Wrap in try/catch so a missing system library
  // (e.g. libcublasLt.so) causes graceful fallback rather than a crash.
  if (has_ep("TensorrtExecutionProvider")) {
    try {
      OrtTensorRTProviderOptions trt_opts{};
      session_options.AppendExecutionProvider_TensorRT(trt_opts);
      RCLCPP_INFO(logger_, "ONNX Runtime: registered TensorrtExecutionProvider");
      registered = true;
    } catch (const Ort::Exception& e) {
      RCLCPP_WARN(logger_, "TensorrtExecutionProvider unavailable: %s", e.what());
    }
  }

  if (has_ep("CUDAExecutionProvider")) {
    try {
      OrtCUDAProviderOptions cuda_opts{};
      session_options.AppendExecutionProvider_CUDA(cuda_opts);
      RCLCPP_INFO(logger_, "ONNX Runtime: registered CUDAExecutionProvider");
      registered = true;
    } catch (const Ort::Exception& e) {
      RCLCPP_WARN(logger_, "CUDAExecutionProvider unavailable: %s", e.what());
    }
  }

  if (has_ep("WebGpuExecutionProvider")) {
    try {
      session_options.AppendExecutionProvider("WebGPU", {});
      RCLCPP_INFO(logger_, "ONNX Runtime: registered WebGpuExecutionProvider");
      registered = true;
    } catch (const Ort::Exception& e) {
      RCLCPP_WARN(logger_, "WebGpuExecutionProvider unavailable: %s", e.what());
    }
  }

  return registered;
}

std::unique_ptr<Ort::Session> RfdetrHandler::create_gpu_session(const std::string& onnx_file) {
  Ort::SessionOptions session_options = build_session_options();
  if (!register_gpu_providers(session_options)) {
    RCLCPP_WARN(logger_, "No GPU execution provider could be registered");
    return nullptr;
  }

  // A registered GPU EP can fail not just at registration time but also
  // later, when ORT actually compiles the graph for it during session
  // creation (e.g. a WebGPU shader requiring f16 on a device without f16
  // support). That failure throws out of the Session constructor itself,
  // so it has to be caught here rather than around AppendExecutionProvider.
  try {
    return std::make_unique<Ort::Session>(env_, onnx_file.c_str(), session_options);
  } catch (const Ort::Exception& e) {
    RCLCPP_WARN(logger_, "Session creation with GPU execution providers failed (%s)", e.what());
  }

  // The usual cause is a float16 model on a device whose GPU provider cannot
  // run float16 kernels (e.g. WebGPU without shader-f16), so retry the GPU
  // providers with the model converted to float32.
  const auto float32_model = load_model_as_float32(onnx_file, logger_);
  if (!float32_model) {
    return nullptr;
  }
  RCLCPP_INFO(logger_, "Retrying the GPU execution providers with the model converted to float32");
  try {
    Ort::SessionOptions retry_options = build_session_options();
    if (!register_gpu_providers(retry_options)) {
      RCLCPP_WARN(logger_, "No GPU execution provider could be registered for the retry");
      return nullptr;
    }
    auto session = std::make_unique<Ort::Session>(env_, float32_model->data(), float32_model->size(), retry_options);
    RCLCPP_WARN(logger_, "Using the model converted to float32 with the GPU execution providers");
    return session;
  } catch (const Ort::Exception& e) {
    RCLCPP_WARN(logger_, "The model converted to float32 failed as well (%s)", e.what());
    return nullptr;
  }
}

void RfdetrHandler::init_session(const std::string& model_path) {
  const std::string onnx_file = model_path + "/onnx/rfdetr.onnx";
  if (!std::filesystem::exists(onnx_file)) {
    throw std::runtime_error("ONNX model file not found: " + onnx_file);
  }

  // List available providers for debugging
  RCLCPP_INFO(logger_, "Available ONNX Runtime execution providers:");
  for (const auto& ep : Ort::GetAvailableProviders()) {
    RCLCPP_INFO(logger_, "  %s", ep.c_str());
  }

  RCLCPP_INFO(logger_, "Loading ONNX model: %s", onnx_file.c_str());
  if (cpu_fallback_forced()) {
    RCLCPP_WARN(logger_, "BITBOTS_VISION_FORCE_CPU is set — forcing CPU-only inference");
  } else {
    session_ = create_gpu_session(onnx_file);
    if (!session_) {
      RCLCPP_WARN(logger_, "No GPU execution provider can run the model — falling back to CPU-only inference");
    }
  }
  if (!session_) {
    session_ = std::make_unique<Ort::Session>(env_, onnx_file.c_str(), build_session_options());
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
  preprocess(bgr_image);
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

void RfdetrHandler::preprocess(const cv::Mat& bgr_image) {
  orig_h_ = bgr_image.rows;
  orig_w_ = bgr_image.cols;

  const int net_h = static_cast<int>(input_shape_[2]);
  const int net_w = static_cast<int>(input_shape_[3]);
  input_data_ = processing::preprocess_image_rfdetr(bgr_image, net_h, net_w);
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
