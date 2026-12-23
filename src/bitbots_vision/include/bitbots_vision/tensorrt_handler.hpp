#pragma once

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>

#include <bitbots_vision/candidate.hpp>
#include <bitbots_vision/model_config.hpp>
#include <bitbots_vision/rfdetr_config.hpp>
#include <bitbots_vision/rfdetr_handler_interface.hpp>
#include <filesystem>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace bitbots_vision {

/// TensorRT-native RF-DETR inference handler (no ONNX Runtime involved),
/// preferred over `RfdetrHandler` whenever TensorRT was found at build time
/// -- see CMakeLists.txt and vision_node.cpp. Targets the TensorRT 8.x
/// shipped with JetPack 5. It uses the binding-index API (`getBindingIndex`,
/// `getBindingDimensions`, `enqueueV2`), which is deprecated since TensorRT
/// 8.5 and removed in TensorRT 10, so moving to a newer JetPack requires
/// porting it to the named-tensor API.
///
/// On first construction for a given model directory, a TensorRT engine is
/// built from `<model_dir>/onnx/rfdetr.onnx` and cached to
/// `<cache>/bitbots_vision/tensorrt/<model_dir name>/rfdetr_trt<version>_r<revision>.engine`,
/// where `<cache>` is `$XDG_CACHE_HOME` or `~/.cache` (this can take
/// several minutes on a Jetson); subsequent runs load the cached engine
/// directly (a few seconds). The cache is rebuilt automatically if the .onnx
/// file is newer than the cached engine or if the cached engine cannot be
/// read or deserialized, and the file name encodes the TensorRT version and
/// the engine build revision so stale engines are never loaded. The cache is
/// written atomically, so an interrupted write never leaves a truncated
/// engine behind. A TensorRT engine is also tied to the GPU it was built on
/// -- delete the cached engine to force a rebuild after a driver upgrade or
/// a GPU swap.
///
/// Inference (input upload, network, output download) is captured into a
/// CUDA graph after the first frame and replayed afterwards, which avoids
/// the launch overhead of enqueueing every layer each frame.
///
/// FP16 is enabled automatically when the platform supports it
/// (`IBuilder::platformHasFastFp16()`, true on all JetPack 5.1.5
/// Xavier/Orin targets); TensorRT decides per-layer whether FP16 or FP32 is
/// used, so this is safe even for layers that don't support FP16. The same
/// fp32 ONNX export used by `RfdetrHandler` is used as the build source --
/// there is no need for a separately-exported fp16 ONNX file here.
class TensorRtHandler : public RfdetrHandlerInterface {
 public:
  TensorRtHandler(const std::string& model_path, const ModelConfig& model_config, const RfdetrConfig& cfg,
                  const rclcpp::Logger& logger);
  ~TensorRtHandler() override;

  TensorRtHandler(const TensorRtHandler&) = delete;
  TensorRtHandler& operator=(const TensorRtHandler&) = delete;

  void reconfigure(const RfdetrConfig& cfg) override;
  void set_image(const cv::Mat& bgr_image) override;
  void set_rgb_image(const cv::Mat& rgb_image) override;
  void predict() override;
  std::vector<Candidate> get_detection_candidates_for(const std::string& class_name) override;
  cv::Mat get_line_mask() override;
  const std::vector<std::string>& detection_class_names() const override;

 private:
  // Generic deleter for TensorRT interface objects: since TensorRT 8.0 these
  // support plain `delete` (the older `->destroy()` pattern is deprecated).
  struct TrtDeleter {
    template <typename T>
    void operator()(T* obj) const {
      delete obj;
    }
  };

  // Forwards TensorRT's internal log messages to the ROS logger.
  class TrtLogger : public nvinfer1::ILogger {
   public:
    explicit TrtLogger(rclcpp::Logger ros_logger) : ros_logger_(std::move(ros_logger)) {}

    void log(Severity severity, const char* msg) noexcept override {
      switch (severity) {
        case Severity::kINTERNAL_ERROR:
        case Severity::kERROR:
          RCLCPP_ERROR(ros_logger_, "[TensorRT] %s", msg);
          break;
        case Severity::kWARNING:
          RCLCPP_WARN(ros_logger_, "[TensorRT] %s", msg);
          break;
        case Severity::kINFO:
          RCLCPP_INFO(ros_logger_, "[TensorRT] %s", msg);
          break;
        case Severity::kVERBOSE:
        default:
          break;  // too noisy to forward by default
      }
    }

   private:
    rclcpp::Logger ros_logger_;
  };

  // ----- TensorRT objects -----
  TrtLogger trt_logger_;
  std::unique_ptr<nvinfer1::IRuntime, TrtDeleter> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine, TrtDeleter> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext, TrtDeleter> context_;
  cudaStream_t stream_{nullptr};

  // ----- Bindings (resolved by name at load time; -1 if not present, only
  // valid for line_mask_binding_idx_) -----
  int input_binding_idx_{-1};
  int dets_binding_idx_{-1};
  int labels_binding_idx_{-1};
  int line_mask_binding_idx_{-1};

  // ----- Device buffers -----
  void* d_input_{nullptr};
  void* d_dets_{nullptr};
  void* d_labels_{nullptr};
  void* d_line_mask_{nullptr};
  std::vector<void*> bindings_;

  // ----- Pinned host buffers (allocated once, so the copies are truly
  // asynchronous and can be part of the CUDA graph) -----
  float* h_input_{nullptr};
  float* h_dets_{nullptr};
  float* h_labels_{nullptr};
  float* h_line_mask_{nullptr};
  size_t input_size_{0};
  size_t dets_size_{0};
  size_t labels_size_{0};
  size_t line_mask_size_{0};

  // ----- CUDA graph of one complete inference (input upload, network,
  // output download). Replaying it avoids the per-kernel launch overhead
  // of enqueueing the many layers of the network every frame. Null if
  // capturing is not possible, in which case the work is enqueued directly.
  cudaGraphExec_t graph_exec_{nullptr};
  bool graph_capture_attempted_{false};

  // ----- Model metadata -----
  int net_h_{0};
  int net_w_{0};
  int64_t num_dets_{0};
  int64_t num_classes_{0};
  int line_mask_h_{0};
  int line_mask_w_{0};
  std::vector<std::string> det_class_names_;

  // ----- Runtime state -----
  RfdetrConfig cfg_;
  rclcpp::Logger logger_;

  int orig_h_{0};
  int orig_w_{0};

  bool prediction_is_fresh_{true};

  std::unordered_map<std::string, std::vector<Candidate>> det_results_;
  cv::Mat line_mask_result_;

  // ----- Helpers -----
  void build_or_load_engine(const std::string& model_path);
  /// Deserialize the cached engine into `engine_`. Returns false (and logs
  /// why) if the cache cannot be read or deserialized, so it gets rebuilt.
  bool load_cached_engine(const std::string& engine_cache_path);
  /// Build the engine from the ONNX model into `engine_` and try to cache it.
  /// Without a cache path, the engine is built but not cached.
  void build_engine(const std::string& onnx_path, const std::optional<std::filesystem::path>& engine_cache_path);
  void allocate_buffers();
  /// Free all CUDA resources. Used by the destructor and when construction
  /// fails part way, since the destructor does not run in that case.
  void release_cuda_resources();
  void preprocess(const cv::Mat& image, bool is_rgb);
  void run_inference();
  /// Enqueue one complete inference on `stream_` without a CUDA graph.
  void enqueue_inference();
  /// Try to capture `enqueue_inference()` into `graph_exec_`.
  void capture_graph();
};

}  // namespace bitbots_vision
