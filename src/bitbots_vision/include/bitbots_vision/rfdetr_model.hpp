#pragma once

#include <cstdint>
#include <initializer_list>
#include <map>
#include <memory>
#include <string>
#include <vector>

struct ggml_context;
struct ggml_tensor;

namespace bitbots_vision {

/// Hyperparameters and weights of an RF-DETR model, loaded from a GGUF file to host memory.
/// The file is created by scripts/convert_rfdetr_onnx_to_gguf.py, which also describes the tensors.
class RfdetrModel {
 public:
  /// Throws if the file is unreadable, or if it isn't a model that is supported by this version of the engine. This
  /// includes the types and shapes of all tensors, so the engines don't have to expect any inconsistencies.
  explicit RfdetrModel(const std::string& path);

  std::vector<std::string> classes;

  // The names correspond to the metadata keys of the file
  int image_size;
  int patch_size;
  int windows;  ///< Number of windows per axis
  int encoder_layers;
  int encoder_heads;
  int projector_blocks;
  int decoder_layers;
  int self_heads;
  int cross_heads;
  int cross_points;
  int line_blocks;
  int line_upscale;
  std::vector<int> global_layers;   ///< Encoder layers with attention between all windows
  std::vector<int> feature_layers;  ///< Encoder layers whose output is used by the projector
  float encoder_attention_scale;
  float decoder_attention_scale;
  float encoder_eps;
  float decoder_eps;

  // Derived from the shape of the weights
  int encoder_dim;
  int decoder_dim;
  int queries;

  int grid() const { return image_size / patch_size; }
  int window_count() const { return windows * windows; }
  /// Every window consists of a class token followed by its patches
  int tokens_per_window() const { return grid() * grid() / window_count() + 1; }
  int tokens() const { return tokens_per_window() * window_count(); }
  int patch_values() const { return patch_size * patch_size * 3; }
  int class_count() const { return static_cast<int>(classes.size()); }
  int mask_size() const { return grid() * line_upscale; }
  bool is_global(int encoder_layer) const;
  /// Row of the token that belongs to the given position of the feature map
  int token_row(int y, int x) const;

  /// Returns a tensor (in host memory) and throws if it is missing or has another shape. The dimensions are given in
  /// the order of ggml, so the first one is contiguous in memory.
  ggml_tensor* tensor(const std::string& name, std::initializer_list<int64_t> shape) const;
  ggml_tensor* tensor(const std::string& name) const;
  const std::map<std::string, ggml_tensor*>& tensors() const { return tensors_; }

 private:
  void validate_hyperparameters() const;
  void validate_tensors() const;

  std::shared_ptr<ggml_context> context_;
  std::map<std::string, ggml_tensor*> tensors_;
};

}  // namespace bitbots_vision
