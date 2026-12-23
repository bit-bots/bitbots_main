#include <ggml.h>
#include <gguf.h>

#include <algorithm>
#include <bitbots_vision/rfdetr_model.hpp>
#include <filesystem>
#include <functional>
#include <stdexcept>

namespace bitbots_vision {

namespace {

constexpr const char* kArchitecture = "rfdetr";
/// Must match FORMAT_VERSION in convert_rfdetr_onnx_to_gguf.py
constexpr uint32_t kFormatVersion = 1;

/// Provides checked access to the metadata, as the functions of gguf abort the process on missing keys or wrong types.
class Metadata {
 public:
  explicit Metadata(const gguf_context* file) : file_(file) {}

  int64_t find(const std::string& key, gguf_type type) const {
    const int64_t id = gguf_find_key(file_, key.c_str());
    if (id < 0) {
      throw std::runtime_error("metadata key '" + key + "' is missing");
    }
    if (gguf_get_kv_type(file_, id) != type) {
      throw std::runtime_error("metadata key '" + key + "' has type " + gguf_type_name(gguf_get_kv_type(file_, id)) +
                               ", expected " + gguf_type_name(type));
    }
    return id;
  }

  std::string string(const std::string& key) const { return gguf_get_val_str(file_, find(key, GGUF_TYPE_STRING)); }

  uint32_t u32(const std::string& key) const { return gguf_get_val_u32(file_, find(prefixed(key), GGUF_TYPE_UINT32)); }

  int positive(const std::string& key) const {
    const uint32_t value = u32(key);
    if (value == 0 || value > 1u << 20) {
      throw std::runtime_error("metadata key '" + key + "' has the implausible value " + std::to_string(value));
    }
    return static_cast<int>(value);
  }

  float f32(const std::string& key) const { return gguf_get_val_f32(file_, find(prefixed(key), GGUF_TYPE_FLOAT32)); }

  std::vector<std::string> strings(const std::string& key) const {
    const int64_t id = find_array(prefixed(key), GGUF_TYPE_STRING);
    std::vector<std::string> values;
    for (size_t i = 0; i < gguf_get_arr_n(file_, id); ++i) {
      values.emplace_back(gguf_get_arr_str(file_, id, i));
    }
    return values;
  }

  std::vector<int> integers(const std::string& key) const {
    const int64_t id = find_array(prefixed(key), GGUF_TYPE_INT32);
    const auto* data = static_cast<const int32_t*>(gguf_get_arr_data(file_, id));
    return {data, data + gguf_get_arr_n(file_, id)};
  }

 private:
  static std::string prefixed(const std::string& key) { return std::string(kArchitecture) + "." + key; }

  int64_t find_array(const std::string& key, gguf_type type) const {
    const int64_t id = find(key, GGUF_TYPE_ARRAY);
    if (gguf_get_arr_type(file_, id) != type) {
      throw std::runtime_error("metadata array '" + key + "' has elements of the wrong type");
    }
    return id;
  }

  const gguf_context* file_;
};

}  // namespace

RfdetrModel::RfdetrModel(const std::string& path) {
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error("model file '" + path + "' does not exist");
  }
  ggml_context* context = nullptr;
  const gguf_init_params params{/*no_alloc=*/false, &context};
  const std::unique_ptr<gguf_context, decltype(&gguf_free)> file(gguf_init_from_file(path.c_str(), params), gguf_free);
  if (!file) {
    throw std::runtime_error("model file '" + path + "' is not a valid GGUF file");
  }
  context_.reset(context, ggml_free);

  const Metadata metadata(file.get());
  const std::string architecture = metadata.string("general.architecture");
  if (architecture != kArchitecture) {
    throw std::runtime_error("model file '" + path + "' contains a model with the architecture '" + architecture +
                             "', expected '" + kArchitecture + "'");
  }
  const uint32_t version = metadata.u32("format_version");
  if (version != kFormatVersion) {
    throw std::runtime_error("model file '" + path + "' has the format version " + std::to_string(version) +
                             ", expected " + std::to_string(kFormatVersion) + ". It needs to be converted again.");
  }

  classes = metadata.strings("classes");
  image_size = metadata.positive("image_size");
  patch_size = metadata.positive("patch_size");
  windows = metadata.positive("window_count");
  encoder_layers = metadata.positive("encoder.layers");
  encoder_heads = metadata.positive("encoder.heads");
  projector_blocks = metadata.positive("projector.blocks");
  decoder_layers = metadata.positive("decoder.layers");
  self_heads = metadata.positive("decoder.self_heads");
  cross_heads = metadata.positive("decoder.cross_heads");
  cross_points = metadata.positive("decoder.cross_points");
  line_blocks = metadata.positive("line.blocks");
  line_upscale = metadata.positive("line.upscale");
  global_layers = metadata.integers("encoder.global_layers");
  feature_layers = metadata.integers("encoder.feature_layers");
  encoder_attention_scale = metadata.f32("encoder.attention_scale");
  decoder_attention_scale = metadata.f32("decoder.attention_scale");
  encoder_eps = metadata.f32("encoder.norm_eps");
  decoder_eps = metadata.f32("decoder.norm_eps");

  for (ggml_tensor* t = ggml_get_first_tensor(context); t != nullptr; t = ggml_get_next_tensor(context, t)) {
    tensors_.emplace(ggml_get_name(t), t);
  }
  encoder_dim = static_cast<int>(tensor("enc.norm.weight")->ne[0]);
  decoder_dim = static_cast<int>(tensor("query.content")->ne[0]);
  queries = static_cast<int>(tensor("query.content")->ne[1]);

  validate_hyperparameters();
  validate_tensors();
}

void RfdetrModel::validate_hyperparameters() const {
  if (classes.empty() || feature_layers.empty()) {
    throw std::runtime_error("the model has no classes or no feature layers");
  }
  if (image_size % (patch_size * windows) != 0 || encoder_dim % encoder_heads != 0 || decoder_dim % self_heads != 0 ||
      decoder_dim % cross_heads != 0 || decoder_dim % 2 != 0 || queries > grid() * grid()) {
    throw std::runtime_error("the hyperparameters of the model are inconsistent");
  }
  for (const std::vector<int>* layers : {&global_layers, &feature_layers}) {
    const bool ascending = std::adjacent_find(layers->begin(), layers->end(), std::greater_equal<>()) == layers->end();
    if (!ascending || (!layers->empty() && (layers->front() < 0 || layers->back() >= encoder_layers))) {
      throw std::runtime_error("the global layers or the feature layers of the model are not sorted or do not exist");
    }
  }
}

/// ggml aborts the process if shapes don't match, and the Vulkan kernels would read outside of the weights
void RfdetrModel::validate_tensors() const {
  const auto check = [&](const std::string& name, ggml_type type, std::initializer_list<int64_t> shape) {
    const ggml_type actual = tensor(name, shape)->type;
    if (actual != type) {
      throw std::runtime_error("tensor '" + name + "' has the type " + ggml_type_name(actual) + ", expected " +
                               ggml_type_name(type));
    }
  };
  const auto linear = [&](const std::string& name, int64_t inputs, int64_t outputs) {
    check(name + ".weight", GGML_TYPE_F16, {inputs, outputs});
    check(name + ".bias", GGML_TYPE_F32, {outputs});
  };
  const auto norm = [&](const std::string& name, int64_t channels) {
    check(name + ".weight", GGML_TYPE_F32, {channels});
    check(name + ".bias", GGML_TYPE_F32, {channels});
  };
  const auto feed_forward = [&](const std::string& layer, int64_t channels) {
    const int64_t hidden = tensor(layer + "fc1.weight")->ne[1];  // Not part of the metadata
    linear(layer + "fc1", channels, hidden);
    linear(layer + "fc2", hidden, channels);
  };
  const int64_t positions = static_cast<int64_t>(grid()) * grid();
  const int64_t dim = decoder_dim;
  const auto box_head = [&](const std::string& name) {
    linear(name + ".0", dim, dim);
    linear(name + ".1", dim, dim);
    linear(name + ".2", dim, 4);
  };

  check("enc.patch.weight", GGML_TYPE_F16, {patch_values(), encoder_dim});
  check("enc.embedding", GGML_TYPE_F32, {encoder_dim, tokens_per_window(), window_count()});
  for (int i = 0; i < encoder_layers; ++i) {
    const std::string layer = "enc." + std::to_string(i) + ".";
    norm(layer + "norm1", encoder_dim);
    linear(layer + "qkv", encoder_dim, 3 * static_cast<int64_t>(encoder_dim));
    linear(layer + "attn_out", encoder_dim, encoder_dim);
    check(layer + "scale1", GGML_TYPE_F32, {encoder_dim});
    norm(layer + "norm2", encoder_dim);
    feed_forward(layer, encoder_dim);
    check(layer + "scale2", GGML_TYPE_F32, {encoder_dim});
  }
  norm("enc.norm", encoder_dim);

  check("proj.cv1.weight", GGML_TYPE_F16, {encoder_dim * static_cast<int64_t>(feature_layers.size()), dim});
  norm("proj.cv1.norm", dim);
  for (int i = 0; i < projector_blocks; ++i) {
    for (const char* convolution : {".cv1", ".cv2"}) {
      const std::string name = "proj." + std::to_string(i) + convolution;
      check(name + ".weight", GGML_TYPE_F16, {3, 3, dim / 2, dim / 2});
      norm(name + ".norm", dim / 2);
    }
  }
  check("proj.cv2.weight", GGML_TYPE_F16, {dim + dim / 2 * projector_blocks, dim});
  norm("proj.cv2.norm", dim);
  norm("proj.norm", dim);

  linear("prop.proj", dim, dim);
  norm("prop.norm", dim);
  linear("prop.class", dim, class_count());
  box_head("prop.box");
  check("prop.anchor_center", GGML_TYPE_F32, {2, positions});
  check("prop.anchor_size", GGML_TYPE_F32, {2, positions});
  check("query.ref_offset", GGML_TYPE_F32, {2, queries});
  check("query.ref_scale", GGML_TYPE_F32, {2, queries});
  check("query.content", GGML_TYPE_F32, {dim, queries});

  const int64_t frequencies = tensor("dec.sin_freq")->ne[0];  // Not part of the metadata
  check("dec.sin_freq", GGML_TYPE_F32, {frequencies});
  check("dec.cos_freq", GGML_TYPE_F32, {frequencies});
  linear("dec.ref.0", frequencies * 8, dim);  // Sines and cosines of the four box parameters
  linear("dec.ref.1", dim, dim);
  const int64_t samples = static_cast<int64_t>(cross_heads) * cross_points;
  for (int i = 0; i < decoder_layers; ++i) {
    const std::string layer = "dec." + std::to_string(i) + ".";
    linear(layer + "self.q", dim, dim);
    linear(layer + "self.k", dim, dim);
    if (i == 0) {
      check(layer + "self.v", GGML_TYPE_F16, {dim / self_heads, queries, self_heads});  // Constant
    } else {
      linear(layer + "self.v", dim, dim);
    }
    linear(layer + "self.out", dim, dim);
    linear(layer + "cross.offsets", dim, samples * 2);
    linear(layer + "cross.weights", dim, samples);
    linear(layer + "cross.v", dim, dim);
    linear(layer + "cross.out", dim, dim);
    feed_forward(layer, dim);
    for (const char* name : {"norm1", "norm2", "norm3"}) {
      norm(layer + name, dim);
    }
  }
  norm("dec.norm", dim);
  linear("head.class", dim, class_count());
  box_head("head.box");

  for (int i = 0; i < line_blocks; ++i) {
    const std::string block = "line." + std::to_string(i) + ".";
    check(block + "dw.weight", GGML_TYPE_F16, {3, 3, 1, dim});
    check(block + "dw.bias", GGML_TYPE_F32, {dim});
    norm(block + "norm", dim);
    linear(block + "pw", dim, dim);
  }
  linear("line.out", dim, 1);
}

bool RfdetrModel::is_global(int encoder_layer) const {
  return std::find(global_layers.begin(), global_layers.end(), encoder_layer) != global_layers.end();
}

int RfdetrModel::token_row(int y, int x) const {
  const int size = grid() / windows;
  const int window = (y / size) * windows + x / size;
  return window * tokens_per_window() + 1 + (y % size) * size + x % size;
}

ggml_tensor* RfdetrModel::tensor(const std::string& name) const {
  const auto it = tensors_.find(name);
  if (it == tensors_.end()) {
    throw std::runtime_error("the model has no tensor '" + name + "'");
  }
  return it->second;
}

ggml_tensor* RfdetrModel::tensor(const std::string& name, std::initializer_list<int64_t> shape) const {
  ggml_tensor* t = tensor(name);
  std::vector<int64_t> expected(shape);
  expected.resize(GGML_MAX_DIMS, 1);
  if (!std::equal(expected.begin(), expected.end(), t->ne)) {
    const auto to_string = [](const int64_t* ne) {
      return std::to_string(ne[0]) + "x" + std::to_string(ne[1]) + "x" + std::to_string(ne[2]) + "x" +
             std::to_string(ne[3]);
    };
    throw std::runtime_error("tensor '" + name + "' has the shape " + to_string(t->ne) + ", expected " +
                             to_string(expected.data()));
  }
  return t;
}

}  // namespace bitbots_vision
