#include <ggml-vulkan.h>

#include <algorithm>
#include <array>
#include <bitbots_vision/rfdetr_engine.hpp>
#include <cstdlib>
#include <deque>
#include <limits>
#include <vulkan_shaders.hpp>  // Generated from src/shaders

#include "ggml_utils.hpp"

namespace bitbots_vision {

namespace {

using Tensor = ggml_tensor*;
using ProgramPtr = std::unique_ptr<ggml_vk_program, Deleter<ggml_vk_program_free>>;

constexpr size_t kMaxNodes = 512;
/// The matrix multiplication works on blocks of this size, so matrices are padded with rows of zeros
constexpr int kTile = 16;
/// Half precision floats, which also store the indices of the proposals, are exact up to this integer
constexpr int kMaxHalfInteger = 2048;
/// Number of invocations of the workgroups which don't use cooperative matrices
constexpr uint32_t kLocalSize = 32;
/// The same for matrices in workgroup scope, supported by all devices that provide them
constexpr uint32_t kFlexibleLocalSize = 128;
/// Shared memory in bytes, which allows the kernels to process larger parts of their inputs at once
constexpr uint32_t kLargeSharedMemory = 32768;

/// Refers to a shader by the name of its generated array
#define SHADER(id) \
  Shader { #id, shaders::id, sizeof(shaders::id) }

/// Selects the variant of a shader for the memory layout of the matrices
#define LAYOUT_SHADER(id) (panels_ ? SHADER(id##_panels) : SHADER(id))

int pad(int value, int alignment) { return (value + alignment - 1) / alignment * alignment; }
int groups(int value, int size) { return (value + size - 1) / size; }

uint32_t bits(float value) {
  uint32_t result;
  std::memcpy(&result, &value, sizeof(result));
  return result;
}

/// Describes the image to the shader, see preprocess.comp
struct ImageLayout {
  uint32_t width;
  uint32_t height;
  uint32_t stride;
  uint32_t offset;
  uint32_t channels;
  uint32_t red;
};

/// The feature maps are stored as matrices [rows][channels] with half precision. All sizes are known when the program
/// is created, so they are passed to the shaders as specialization constants.
class VulkanEngine : public RfdetrEngine {
 public:
  VulkanEngine(const RfdetrModel& model, ggml_backend_dev_t device)
      : model_(model),
        backend_(make_backend(device)),
        weight_context_(make_context(kMaxNodes)),
        context_(make_context(kMaxNodes * 2, kMaxNodes)) {
    if (!ggml_backend_is_vk(backend_.get())) {
      throw std::runtime_error("the device does not belong to the Vulkan backend");
    }
    ggml_backend_vk_get_device_caps(backend_.get(), &caps_);
    select_shaders();
    build();
    description_ = std::string(ggml_backend_dev_description(device)) + " (Vulkan, " + variant_ + ")";
  }

  void set_image(const ImageView& image, const ImageMemory& memory) override {
    has_image_ = false;
    if (!image.valid()) {
      throw std::invalid_argument("the image is invalid");
    }
    size_t offset = 0;
    if (share_memory(image, memory)) {
      offset = memory_offset_ + static_cast<size_t>(image.data - memory.data);
    } else {
      copy(image);
    }
    if (offset + image.size() > std::numeric_limits<uint32_t>::max()) {
      throw std::invalid_argument("the image is too large");
    }
    const ImageLayout layout{uint32_t(image.width), uint32_t(image.height),     uint32_t(image.step),
                             uint32_t(offset),      uint32_t(image.channels()), image.red_first() ? 0u : 2u};
    std::memcpy(ggml_vk_program_input(program_.get()), &layout, sizeof(layout));
    has_image_ = true;
  }

  bool uses_image_memory() const override { return memory_is_shared_; }

  void run() override {
    if (!has_image_) {
      throw std::logic_error("there is no image to process");
    }
    if (ggml_vk_program_run(program_.get()) != GGML_STATUS_SUCCESS) {
      throw std::runtime_error("inference failed on " + description_);
    }
  }

  const float* boxes() const override { return output(); }
  const float* scores() const override { return output() + model_.queries * 4; }
  const float* mask() const override { return output() + mask_offset(); }
  std::string description() const override { return description_; }
  void print_timings() const override { ggml_vk_program_print_timings(program_.get()); }

 private:
  struct Shader {
    const char* name;
    const uint32_t* code;
    size_t size;
  };

  /// Description of a linear layer, see linear.comp. Everything that is left empty is derived or not used.
  struct Linear {
    std::vector<std::string> names;  ///< Multiple layers with the same input are computed as a single one
    Tensor x;
    int rows;
    int inputs;
    int stride{0};     ///< Channels of x, equal to the number of inputs by default
    int offset{0};     ///< First channel of x
    int first_row{0};  ///< First row of x
    int x_rows{0};     ///< Rows of x if it is not the whole tensor
    enum { kNone, kRelu, kGelu } activation{kNone};
    Tensor residual{nullptr};
    std::string scale{};     ///< Name of the factors that are applied to the result before the residual is added
    Tensor second{nullptr};  ///< Is added to x
    Tensor weight{nullptr};
    Tensor bias{nullptr};
    enum { kNoBias, kRowBias, kFullBias } bias_mode{kRowBias};
    int convolution_channels{0};
    int convolution_width{0};
  };

  struct Norm {
    std::string name;
    Tensor x;
    int rows;
    int channels;
    float eps;
    bool silu{false};
    Tensor row_map{nullptr};
    Tensor destination{nullptr};  ///< Existing matrix that is written instead of creating a new one
    int offset{0};                ///< First channel of the destination
  };

  struct LinearLayout {
    uint32_t local_size;
    int block_m, block_n;  ///< Outputs and rows per workgroup
    int tiles_m, tiles_n;  ///< Tiles per subgroup
    int chunk;             ///< Inputs that are processed at once
    int parts;             ///< Parts of the workgroup that process different inputs
    int unroll;            ///< Unrolled iterations, only used with matrices in workgroup scope
    bool flexible;         ///< Use matrices in workgroup scope
  };

  struct Upload {
    Tensor tensor;
    std::vector<uint8_t> data;
  };

  const float* output() const { return static_cast<const float*>(ggml_vk_program_output(program_.get())); }
  int mask_offset() const { return model_.queries * (4 + model_.class_count()); }

  /// The kernels access their inputs in blocks, so they would compute wrong results for some dimensions
  /// Lets the device access the memory of the image. Returns false if this isn't possible.
  bool share_memory(const ImageView& image, const ImageMemory& memory) {
    if (memory.owner == nullptr) {
      memory_ = {};
      memory_is_shared_ = false;
      return false;
    }
    if (image.data < memory.data || image.data + image.size() > memory.data + memory.size) {
      throw std::invalid_argument("the image is not part of the provided memory");
    }
    if (!(memory == memory_)) {  // Otherwise the previous result is still valid, even if it was not possible
      memory_is_shared_ = ggml_vk_program_import_external(program_.get(), memory.data, memory.size, &memory_offset_);
      if (memory_is_shared_) {
        copy_ = nullptr;  // Replaced by the shared memory
      }
      memory_ = memory;
    }
    return memory_is_shared_;
  }

  void copy(const ImageView& image) {
    if (copy_ == nullptr || copy_size_ < image.size()) {
      copy_ = ggml_vk_program_alloc_external(program_.get(), image.size());
      copy_size_ = image.size();
      if (copy_ == nullptr) {
        throw std::runtime_error("could not allocate memory for the image on " + description_);
      }
    }
    std::memcpy(copy_, image.data, image.size());
  }

  static void require(bool condition, const std::string& problem) {
    if (!condition) {
      throw std::runtime_error("the kernels do not support this model: " + problem);
    }
  }

  /// Selects the fastest kernels that are supported by the device. Storing half precision floats is always supported,
  /// because ggml ignores other devices.
  void select_shaders() {
    const bool khr = caps_.fp16 && caps_.coopmat_khr;
    const bool nv = caps_.fp16 && caps_.coopmat_nv;
    const bool cm2 = khr && caps_.coopmat2;
    // Allows to test all variants on the same device
    const char* requested = std::getenv("BITBOTS_VISION_KERNELS");
    const std::string kernels = requested != nullptr ? requested
                                : cm2                ? "cm2"
                                : khr                ? "khr"
                                : nv                 ? "nv"
                                : caps_.fp16         ? "fp16"
                                                     : "fp32";
    if ((kernels == "khr" && khr) || (kernels == "cm2" && cm2)) {
      cooperative_ = true;
      linear_ = SHADER(linear_khr);
      linear_extra_ = SHADER(linear_extra_khr);
      linear_split_ = SHADER(linear_split_khr);
      linear_extra_split_ = SHADER(linear_extra_split_khr);
      attention_ = SHADER(attention_khr);
      variant_ = "KHR cooperative matrices";
      if (kernels == "cm2") {
        // Small layers still use matrices in subgroup scope
        flexible_ = true;
        linear_flexible_ = SHADER(linear_cm2);
        linear_extra_flexible_ = SHADER(linear_extra_cm2);
        attention_flexible_ = SHADER(attention_cm2);
        variant_ = "NV cooperative matrices 2";
      }
    } else if (kernels == "nv" && nv) {
      cooperative_ = true;
      panels_ = true;
      linear_panels_ = SHADER(linear_panels_nv);
      linear_extra_panels_ = SHADER(linear_extra_panels_nv);
      attention_panels_ = SHADER(attention_panels_nv);
      variant_ = "NV cooperative matrices";
    } else if (kernels == "fp16" && caps_.fp16) {
      linear_ = SHADER(linear_fp16);
      linear_extra_ = SHADER(linear_extra_fp16);
      attention_ = SHADER(attention);
      variant_ = "half precision arithmetic";
    } else if (kernels == "fp32") {
      linear_ = SHADER(linear_fp32);
      linear_extra_ = SHADER(linear_extra_fp32);
      attention_ = SHADER(attention);
      variant_ = "full precision arithmetic";
    } else {
      throw std::runtime_error("BITBOTS_VISION_KERNELS is set to '" + kernels +
                               "', which is unknown or not supported by the device");
    }
  }

  // ---------------------------------------------------------------------------
  // Weights
  // ---------------------------------------------------------------------------

  Tensor constant(ggml_type type, int columns, int rows, const std::string& name, const void* data) {
    const Tensor tensor = ggml_new_tensor_2d(weight_context_.get(), type, columns, rows);
    ggml_set_name(tensor, name.c_str());
    const auto* bytes = static_cast<const uint8_t*>(data);
    uploads_.push_back({tensor, {bytes, bytes + ggml_nbytes(tensor)}});
    return tensor;
  }

  /// Concatenates the rows of matrices with half precision
  Tensor matrix(const std::vector<std::string>& names, int columns) {
    std::vector<ggml_fp16_t> data;
    for (const std::string& name : names) {
      const Tensor host = model_.tensor(name);
      if (host->ne[0] != columns || host->ne[2] != 1 || host->ne[3] != 1 || host->type != GGML_TYPE_F16) {
        throw std::runtime_error("tensor '" + name + "' has an unexpected type or shape");
      }
      const auto* values = static_cast<const ggml_fp16_t*>(host->data);
      data.insert(data.end(), values, values + ggml_nelements(host));
    }
    const int rows = pad(static_cast<int>(data.size()) / columns, kTile);
    data.resize(static_cast<size_t>(rows) * columns, 0);
    return constant(GGML_TYPE_F16, columns, rows, names.front(), data.data());
  }

  /// Concatenates vectors with full precision
  Tensor vector(const std::vector<std::string>& names) {
    std::vector<float> data;
    for (const std::string& name : names) {
      const Tensor host = model_.tensor(name);
      if (host->type != GGML_TYPE_F32) {
        throw std::runtime_error("tensor '" + name + "' has an unexpected type");
      }
      const auto* values = static_cast<const float*>(host->data);
      data.insert(data.end(), values, values + ggml_nelements(host));
    }
    data.resize(pad(static_cast<int>(data.size()), kTile), 0.0f);
    return constant(GGML_TYPE_F32, static_cast<int>(data.size()), 1, names.front(), data.data());
  }

  /// Weights of a 3x3 convolution as matrix [output channels][taps * input channels]
  Tensor convolution_weight(const std::string& name, int channels) {
    const Tensor host = model_.tensor(name, {3, 3, channels, channels});
    const auto* values = static_cast<const ggml_fp16_t*>(host->data);
    std::vector<ggml_fp16_t> data(ggml_nelements(host));
    for (int out = 0; out < channels; ++out) {
      for (int in = 0; in < channels; ++in) {
        for (int tap = 0; tap < 9; ++tap) {
          data[(out * 9 + tap) * channels + in] = values[(out * channels + in) * 9 + tap];
        }
      }
    }
    return constant(GGML_TYPE_F16, channels * 9, channels, name, data.data());
  }

  /// Weights of a depthwise 3x3 convolution as matrix [taps][channels] with full precision
  Tensor depthwise_weight(const std::string& name, int channels) {
    const Tensor host = model_.tensor(name, {3, 3, 1, channels});
    const auto* values = static_cast<const ggml_fp16_t*>(host->data);
    std::vector<float> data(ggml_nelements(host));
    for (int channel = 0; channel < channels; ++channel) {
      for (int tap = 0; tap < 9; ++tap) {
        data[tap * channels + channel] = ggml_fp16_to_fp32(values[channel * 9 + tap]);
      }
    }
    return constant(GGML_TYPE_F32, channels, 9, name, data.data());
  }

  /// Constant values of the self attention, stored as [heads][queries][head dim] in the file
  Tensor attention_values(const std::string& name) {
    const int heads = model_.self_heads;
    const int dim = model_.decoder_dim / heads;
    const Tensor host = model_.tensor(name, {dim, model_.queries, heads});
    const auto* values = static_cast<const ggml_fp16_t*>(host->data);
    std::vector<ggml_fp16_t> data(ggml_nelements(host));
    for (int head = 0; head < heads; ++head) {
      for (int query = 0; query < model_.queries; ++query) {
        std::copy_n(values + (head * model_.queries + query) * dim, dim, data.data() + (query * heads + head) * dim);
      }
    }
    const Tensor result = constant(GGML_TYPE_F16, model_.decoder_dim, model_.queries, name, data.data());
    to_panels(result);
    return result;
  }

  /// Changes the memory layout of a constant matrix if necessary. It must only be called once per matrix.
  void to_panels(Tensor tensor) {
    if (!panels_) {
      return;
    }
    const auto columns = static_cast<size_t>(tensor->ne[0]);
    const auto rows = static_cast<size_t>(tensor->ne[1]);
    const auto item =
        std::find_if(uploads_.begin(), uploads_.end(), [&](const Upload& u) { return u.tensor == tensor; });
    if (item == uploads_.end() || columns % kTile != 0) {
      throw std::logic_error("only constant matrices with complete panels can be converted");
    }
    const std::vector<uint8_t> source = item->data;
    const auto* from = reinterpret_cast<const ggml_fp16_t*>(source.data());
    auto* to = reinterpret_cast<ggml_fp16_t*>(item->data.data());
    for (size_t row = 0; row < rows; ++row) {
      for (size_t panel = 0; panel < columns / kTile; ++panel) {
        std::copy_n(from + row * columns + panel * kTile, kTile, to + (panel * rows + row) * kTile);
      }
    }
  }

  Tensor row_map(const std::string& name, const std::vector<int32_t>& rows) {
    return constant(GGML_TYPE_I32, static_cast<int>(rows.size()), 1, name, rows.data());
  }

  void upload_weights() {
    weight_buffer_.reset(ggml_backend_alloc_ctx_tensors(weight_context_.get(), backend_.get()));
    if (!weight_buffer_) {
      throw std::runtime_error("could not allocate memory for the weights");
    }
    for (const Upload& item : uploads_) {
      upload(item.tensor, item.data.data());
    }
    uploads_.clear();
  }

  // ---------------------------------------------------------------------------
  // Kernels
  // ---------------------------------------------------------------------------

  Tensor kernel(const Shader& shader, const std::string& name, uint32_t local_size, std::vector<uint32_t> constants,
                std::array<int, 3> group_count, std::vector<Tensor> sources, Tensor destination,
                ggml_type type = GGML_TYPE_F16, int columns = 0, int rows = 0) {
    constants.insert(constants.begin(), local_size);
    if (constants.size() > GGML_VK_KERNEL_MAX_SPEC) {
      throw std::logic_error("too many specialization constants");
    }
    ggml_vk_kernel& k = kernels_.emplace_back();
    k = {};
    k.name = shader.name;
    k.spirv = shader.code;
    k.spirv_size = shader.size;
    // Vulkan only allows to require subgroups that fit into the workgroup. The others are kernels without cooperative
    // matrices, which work with any size, so the driver can choose it.
    const bool fits = caps_.subgroup_size_control && local_size % caps_.subgroup_size == 0;
    k.subgroup_size = fits ? caps_.subgroup_size : 0;
    k.n_spec = static_cast<uint32_t>(constants.size());
    std::copy(constants.begin(), constants.end(), k.spec);
    std::copy(group_count.begin(), group_count.end(), k.groups);
    const Tensor result = ggml_vk_kernel_node(context_.get(), &k, destination, type, columns, rows, sources.data(),
                                              static_cast<int>(sources.size()));
    ggml_set_name(result, name.c_str());
    return result;
  }

  /// The same for matrices in workgroup scope. Returns false if the layer is too small for them.
  bool flexible_layout(int outputs, const Linear& l, LinearLayout& layout) const {
    const int large = 4 * kTile;
    const int small = 2 * kTile;
    const auto fits = [&](int block) { return outputs % block == 0 && l.rows >= block; };
    // Small blocks need more memory bandwidth, but they utilize more cores
    const int workgroups = groups(outputs, large) * groups(l.rows, large);
    const bool utilized = workgroups * 3 > static_cast<int>(caps_.shader_cores) * 2;
    const int block = fits(large) && (utilized || !fits(small)) ? large : small;
    // Loading many columns at once is much faster
    const int chunk = 4 * kTile;
    if (!fits(block) || l.inputs % chunk != 0 || l.convolution_channels % chunk != 0) {
      return false;
    }
    layout.flexible = true;
    layout.local_size = kFlexibleLocalSize;
    layout.block_m = layout.block_n = block;
    layout.tiles_m = layout.tiles_n = layout.parts = 1;
    layout.chunk = chunk;
    layout.unroll = 8;
    while (l.inputs / chunk % layout.unroll != 0) {
      --layout.unroll;
    }
    return true;
  }

  /// Determines how a matrix multiplication is distributed. Large blocks need less memory bandwidth, but they don't
  /// utilize all cores of large GPUs. These values were determined by measurements.
  LinearLayout linear_layout(int outputs, const Linear& l) const {
    const int inputs = l.inputs;
    const int rows = l.rows;
    LinearLayout layout{};
    if (flexible_ && flexible_layout(outputs, l, layout)) {
      return layout;
    }
    layout.tiles_m = outputs % (2 * kTile) == 0 ? 2 : 1;
    layout.tiles_n = 2;
    layout.block_m = layout.tiles_m * kTile;
    layout.block_n = layout.tiles_n * kTile;
    layout.chunk = kTile;
    layout.parts = 1;
    layout.unroll = 1;
    // Deep multiplications are limited by the latency of the memory
    const int deep = 1024;
    if (inputs >= deep && inputs % (2 * kTile) == 0 && caps_.max_shared_memory >= kLargeSharedMemory) {
      layout.chunk = 2 * kTile;
    }
    if (!cooperative_) {
      layout.block_n = 4 * kTile;
      layout.local_size = static_cast<uint32_t>(layout.block_m * layout.block_n / (8 * 8));  // See linear.comp
      return layout;
    }
    layout.local_size = caps_.subgroup_size;
    const auto grow = [&](int& block, bool divisible) {
      if (divisible && layout.local_size * 2 <= caps_.max_workgroup_invocations) {
        layout.local_size *= 2;
        block *= 2;
      }
    };
    grow(layout.block_n, true);
    grow(layout.block_m, outputs % (layout.block_m * 2) == 0);
    if (outputs >= deep && layout.chunk == kTile) {
      grow(layout.block_m, outputs % (layout.block_m * 2) == 0);
    }

    // Split the inputs if there are only a few workgroups per core. Otherwise, their latency limits the speed.
    const int workgroups = outputs / layout.block_m * groups(rows, layout.block_n);
    const auto split = [&](int block, int parts) {
      LinearLayout s = layout;
      s.block_m = s.block_n = block;
      s.chunk = kTile;
      s.parts = parts;
      s.local_size = caps_.subgroup_size * static_cast<uint32_t>(parts * block * block / (4 * kTile * kTile));
      const int shared_memory = parts * (4 * block * s.chunk * 2 + block * block * 4);
      if (outputs % block == 0 && inputs % (s.chunk * parts) == 0 && s.local_size <= caps_.max_workgroup_invocations &&
          static_cast<uint32_t>(shared_memory) <= caps_.max_shared_memory) {
        layout = s;
      }
    };
    const int cores = static_cast<int>(caps_.shader_cores);
    if (inputs >= deep && workgroups * 2 < cores) {
      split(2 * kTile, 4);
    } else if (inputs >= deep && workgroups < cores) {
      split(4 * kTile, 2);
    }
    return layout;
  }

  /// Returns the matrix [rows][outputs], whose number of outputs is padded
  Tensor linear(const Linear& l) {
    std::vector<std::string> weights, biases;
    for (const std::string& name : l.names) {
      weights.push_back(name + ".weight");
      biases.push_back(name + ".bias");
    }
    const Tensor weight = l.weight != nullptr ? l.weight : matrix(weights, l.inputs);
    const Tensor bias = l.bias != nullptr ? l.bias : l.bias_mode == Linear::kNoBias ? weight : vector(biases);
    const int outputs = static_cast<int>(weight->ne[1]);
    if (panels_) {
      return linear_panels(l, weight, bias);
    }
    const LinearLayout layout = linear_layout(outputs, l);
    require(l.rows >= layout.block_n, l.names.front() + " has too few rows");
    require(l.inputs % layout.chunk == 0, l.names.front() + " has an unsupported number of inputs");
    std::vector<Tensor> sources{weight, l.x, bias};
    uint32_t extra = 0;
    if (l.second != nullptr || l.residual != nullptr) {
      extra = l.second != nullptr ? 3 : l.scale.empty() ? 2 : 1;
      sources.push_back(l.second != nullptr ? l.second : l.residual);
      sources.push_back(l.scale.empty() ? bias : vector({l.scale}));
    }
    const int stride = l.stride > 0 ? l.stride : l.inputs;
    const Shader& shader = layout.flexible    ? (extra != 0 ? linear_extra_flexible_ : linear_flexible_)
                           : layout.parts > 1 ? (extra != 0 ? linear_extra_split_ : linear_split_)
                                              : (extra != 0 ? linear_extra_ : linear_);
    return kernel(
        shader, l.names.front(), layout.local_size,
        {uint32_t(layout.block_m), uint32_t(layout.block_n), uint32_t(l.inputs), uint32_t(stride), uint32_t(outputs),
         uint32_t(l.activation), extra, uint32_t(l.first_row * stride + l.offset), uint32_t(l.convolution_channels),
         uint32_t(l.convolution_width), uint32_t(l.bias_mode), uint32_t(l.rows), uint32_t(layout.chunk),
         uint32_t(layout.tiles_m), uint32_t(layout.tiles_n), uint32_t(layout.parts), uint32_t(layout.unroll)},
        {outputs / layout.block_m, groups(l.rows, layout.block_n), 1}, sources, nullptr, GGML_TYPE_F16, outputs,
        l.rows);
  }

  /// The same for matrices that are stored as panels. Every workgroup is a single subgroup, which is the fastest option
  /// on a Jetson, because it needs neither shared memory nor synchronization for its inputs.
  Tensor linear_panels(const Linear& l, Tensor weight, Tensor bias) {
    const int outputs = static_cast<int>(weight->ne[1]);
    const int tiles_m = outputs % (2 * kTile) == 0 ? 2 : 1;
    const int tiles_n = 2;
    int unroll = 4;  // Larger and smaller values are slower
    while (l.inputs / kTile % unroll != 0) {
      --unroll;
    }
    const std::string& name = l.names.front();
    require(l.rows >= tiles_n * kTile, name + " has too few rows");
    require(outputs % kTile == 0, name + " has an unsupported number of outputs");
    require(l.inputs % kTile == 0 && l.offset % kTile == 0 && l.convolution_channels % kTile == 0,
            name + " has an unsupported number of inputs");
    to_panels(weight);
    std::vector<Tensor> sources{weight, l.x, bias};
    uint32_t extra = 0;
    if (l.second != nullptr || l.residual != nullptr) {
      extra = l.second != nullptr ? 3 : l.scale.empty() ? 2 : 1;
      sources.push_back(l.second != nullptr ? l.second : l.residual);
      sources.push_back(l.scale.empty() ? bias : vector({l.scale}));
    }
    return kernel(
        extra != 0 ? linear_extra_panels_ : linear_panels_, name, caps_.subgroup_size,
        {uint32_t(tiles_m), uint32_t(tiles_n), uint32_t(l.inputs), uint32_t(l.x_rows > 0 ? l.x_rows : l.x->ne[1]),
         uint32_t(l.first_row), uint32_t(l.offset), uint32_t(outputs), uint32_t(l.rows), uint32_t(l.activation), extra,
         uint32_t(l.convolution_channels), uint32_t(l.convolution_width), uint32_t(l.bias_mode), uint32_t(unroll)},
        {outputs / (tiles_m * kTile), groups(l.rows, tiles_n * kTile), 1}, sources, nullptr, GGML_TYPE_F16, outputs,
        l.rows);
  }

  Tensor norm(const Norm& n) {
    const Tensor weight = vector({n.name + ".weight"});
    const Tensor bias = vector({n.name + ".bias"});
    require(n.channels % 4 == 0 && n.x->ne[0] % 4 == 0, n.name + " has an unsupported number of channels");
    const int stride_out = n.destination != nullptr ? static_cast<int>(n.destination->ne[0]) : n.channels;
    return kernel(LAYOUT_SHADER(norm), n.name, kLocalSize,
                  {uint32_t(n.channels), uint32_t(n.x->ne[0]), uint32_t(stride_out), uint32_t(n.rows), bits(n.eps),
                   uint32_t(n.silu), uint32_t(n.row_map != nullptr), uint32_t(n.offset), uint32_t(n.x->ne[1]),
                   uint32_t(n.destination != nullptr ? n.destination->ne[1] : n.rows)},
                  {n.rows, 1, 1}, {n.x, weight, bias, n.row_map != nullptr ? n.row_map : bias}, n.destination,
                  GGML_TYPE_F16, n.channels, n.rows);
  }

  /// Queries and keys are consecutive columns of the same matrix
  Tensor attention(const std::string& name, Tensor qk, Tensor v, int value_offset, int dim, int heads, int rows,
                   int windows, float scale) {
    const bool large = caps_.max_shared_memory >= kLargeSharedMemory;
    require(dim / heads % kTile == 0, name + " has an unsupported head dimension");
    require(rows >= 2 * kTile, name + " has too few rows");
    if (panels_) {
      // Larger blocks need more shared memory, which limits the number of workgroups that run at the same time
      const int queries = 2 * kTile;
      const int keys = kTile;
      return kernel(attention_panels_, name, caps_.subgroup_size,
                    {uint32_t(dim / heads), uint32_t(rows), uint32_t(rows * windows), uint32_t(dim),
                     uint32_t(value_offset), bits(scale), uint32_t(queries), uint32_t(keys)},
                    {groups(rows, queries), heads, windows}, {qk, v}, nullptr, GGML_TYPE_F16, dim, rows * windows);
    }
    const int flexible_queries = 2 * kTile;
    const int flexible_keys = 5 * kTile;
    if (flexible_ && rows >= flexible_keys) {
      return kernel(
          attention_flexible_, name, kFlexibleLocalSize,
          {uint32_t(dim / heads), uint32_t(rows), uint32_t(qk->ne[0]), uint32_t(v->ne[0]), uint32_t(dim), uint32_t(dim),
           uint32_t(value_offset), bits(scale), uint32_t(flexible_queries), uint32_t(flexible_keys)},
          {groups(rows, flexible_queries), heads, windows}, {qk, v}, nullptr, GGML_TYPE_F16, dim, rows * windows);
    }
    const int query_block = cooperative_ || large ? 2 * kTile : kTile;
    const int key_block = cooperative_ ? std::min(large ? 5 : 2, rows / kTile) * kTile : kTile;
    return kernel(attention_, name, cooperative_ ? caps_.subgroup_size : 2 * kLocalSize,
                  {uint32_t(dim / heads), uint32_t(rows), uint32_t(qk->ne[0]), uint32_t(v->ne[0]), uint32_t(dim),
                   uint32_t(dim), uint32_t(value_offset), bits(scale), uint32_t(query_block), uint32_t(key_block)},
                  {groups(rows, query_block), heads, windows}, {qk, v}, nullptr, GGML_TYPE_F16, dim, rows * windows);
  }

  // ---------------------------------------------------------------------------
  // Model
  // ---------------------------------------------------------------------------

  /// Returns the features of multiple layers as [grid * grid][layers * dim]
  Tensor encoder() {
    const int tokens = model_.tokens();
    const int dim = model_.encoder_dim;
    const int grid = model_.grid();
    const float eps = model_.encoder_eps;
    std::vector<int32_t> rows;
    for (int y = 0; y < grid; ++y) {
      for (int x = 0; x < grid; ++x) {
        rows.push_back(model_.token_row(y, x));
      }
    }
    const Tensor feature_map = row_map("feature_map", rows);
    const int feature_count = static_cast<int>(model_.feature_layers.size());
    Tensor features = ggml_new_tensor_2d(context_.get(), GGML_TYPE_F16, feature_count * dim, grid * grid);

    image_ = ggml_new_tensor_1d(context_.get(), GGML_TYPE_I32, 1);  // Placeholder for host memory
    input_ = ggml_new_tensor_1d(context_.get(), GGML_TYPE_I32, sizeof(ImageLayout) / sizeof(int32_t));
    ggml_set_input(input_);
    const Tensor patches =
        kernel(LAYOUT_SHADER(preprocess), "preprocess", kLocalSize,
               {uint32_t(model_.image_size), uint32_t(model_.patch_size), uint32_t(model_.windows), uint32_t(tokens)},
               {tokens, 1, 1}, {image_, input_}, nullptr, GGML_TYPE_F16, model_.patch_values(), tokens);
    Linear embedding{{"enc.patch"}, patches, tokens, model_.patch_values()};
    model_.tensor("enc.embedding", {dim, model_.tokens_per_window(), model_.window_count()});
    embedding.bias = vector({"enc.embedding"});
    embedding.bias_mode = Linear::kFullBias;
    Tensor x = linear(embedding);
    int feature = 0;
    for (int i = 0; i < model_.encoder_layers; ++i) {
      const std::string layer = "enc." + std::to_string(i) + ".";
      const int windows = model_.is_global(i) ? 1 : model_.window_count();
      Tensor h = norm({layer + "norm1", x, tokens, dim, eps});
      h = linear({{layer + "qkv"}, h, tokens, dim});
      h = attention(layer + "attention", h, h, 2 * dim, dim, model_.encoder_heads, tokens / windows, windows,
                    model_.encoder_attention_scale);
      Linear out{{layer + "attn_out"}, h, tokens, dim};
      out.residual = x;
      out.scale = layer + "scale1";
      x = linear(out);
      h = norm({layer + "norm2", x, tokens, dim, eps});
      Linear fc1{{layer + "fc1"}, h, tokens, dim};
      fc1.activation = Linear::kGelu;
      h = linear(fc1);
      Linear fc2{{layer + "fc2"}, h, tokens, static_cast<int>(h->ne[0])};
      fc2.residual = x;
      fc2.scale = layer + "scale2";
      x = linear(fc2);
      if (feature < feature_count && model_.feature_layers[feature] == i) {
        Norm n{"enc.norm", x, grid * grid, dim, eps};
        n.row_map = feature_map;
        n.destination = features;
        n.offset = feature * dim;
        features = norm(n);
        ++feature;
      }
    }
    if (feature != feature_count) {
      throw std::runtime_error("the feature layers of the model are not sorted");
    }
    return features;
  }

  /// Returns the feature map [grid * grid][decoder dim]. The convolutions work on feature maps with a border of zeros.
  Tensor projector(Tensor x) {
    const int grid = model_.grid();
    const int width = grid + 2;
    const int channels = model_.decoder_dim;
    const int half = channels / 2;
    const float eps = model_.encoder_eps;
    const int first = width + 1;                             // Position of the first pixel inside of the border
    const int convolution_rows = width * (grid - 1) + grid;  // From the first to the last pixel
    std::vector<int32_t> add_border, convolution_border, remove_border;
    for (int y = -1; y <= grid; ++y) {
      for (int px = -1; px <= grid; ++px) {
        const bool inside = y >= 0 && y < grid && px >= 0 && px < grid;
        const int row = y * width + px;
        add_border.push_back(inside ? y * grid + px : -1);
        convolution_border.push_back(inside ? row : -1);
        if (inside) {
          remove_border.push_back(row);
        }
      }
    }
    const Tensor add_border_map = row_map("add_border", add_border);
    const Tensor convolution_map = row_map("convolution_border", convolution_border);
    const Tensor remove_border_map = row_map("remove_border", remove_border);

    const int total = channels + half * model_.projector_blocks;
    Tensor all = ggml_new_tensor_2d(context_.get(), GGML_TYPE_F16, total, width * width);

    Linear cv1{{"proj.cv1"}, x, grid * grid, static_cast<int>(x->ne[0])};
    cv1.bias_mode = Linear::kNoBias;
    Norm first_norm{"proj.cv1.norm", linear(cv1), width * width, channels, eps};
    first_norm.silu = true;
    first_norm.row_map = add_border_map;
    first_norm.destination = all;
    all = norm(first_norm);

    for (int i = 0; i < model_.projector_blocks; ++i) {
      const std::string block = "proj." + std::to_string(i) + ".";
      const auto convolution = [&](const std::string& name, Tensor source, int offset, Tensor destination,
                                   int destination_offset) {
        Linear conv{{name}, source, convolution_rows, half * 9};
        conv.weight = convolution_weight(name + ".weight", half);
        conv.bias_mode = Linear::kNoBias;
        conv.stride = static_cast<int>(source->ne[0]);
        conv.offset = offset;
        conv.convolution_channels = half;
        conv.convolution_width = width;
        Norm n{name + ".norm", linear(conv), width * width, half, eps};
        n.silu = true;
        n.row_map = convolution_map;
        n.destination = destination;
        n.offset = destination_offset;
        return norm(n);
      };
      const Tensor h = convolution(block + "cv1", all, half * (i + 1), nullptr, 0);
      all = convolution(block + "cv2", h, 0, all, channels + half * i);
    }

    Linear cv2{{"proj.cv2"}, all, convolution_rows, total};
    cv2.first_row = first;
    cv2.bias_mode = Linear::kNoBias;
    Norm last{"proj.cv2.norm", linear(cv2), grid * grid, channels, eps};
    last.silu = true;
    last.row_map = remove_border_map;
    return norm({"proj.norm", norm(last), grid * grid, channels, eps});
  }

  /// Three linear layers with ReLU activations
  Tensor mlp(const std::string& name, Tensor x, int rows) {
    for (int i = 0; i < 3; ++i) {
      Linear l{{name + "." + std::to_string(i)}, x, rows, model_.decoder_dim};
      l.stride = static_cast<int>(x->ne[0]);
      l.activation = i < 2 ? Linear::kRelu : Linear::kNone;
      x = linear(l);
    }
    return x;
  }

  void detection_head(Tensor memory, Tensor& output) {
    const int grid = model_.grid();
    const int positions = grid * grid;
    const int queries = model_.queries;
    const int dim = model_.decoder_dim;
    const uint32_t classes = static_cast<uint32_t>(model_.class_count());
    const float eps = model_.decoder_eps;
    require(classes <= kTile, "too many classes");
    require(positions <= kMaxHalfInteger, "too many proposals");
    require(dim / model_.cross_heads % 4 == 0, "unsupported head dimension of the cross attention");

    // Select the proposals with the highest class score
    const Tensor projected = linear({{"prop.proj"}, memory, positions, dim});
    // These have the same input, so they can run at the same time
    std::vector<Tensor> cross_values;
    for (int i = 0; i < model_.decoder_layers; ++i) {
      cross_values.push_back(linear({{"dec." + std::to_string(i) + ".cross.v"}, memory, positions, dim}));
    }
    const Tensor proposals = norm({"prop.norm", projected, positions, dim, eps});
    const Tensor proposal_scores = linear({{"prop.class"}, proposals, positions, dim});
    const int selected_stride = dim + kTile;
    const Tensor selected =
        kernel(LAYOUT_SHADER(select), "select", kLocalSize,
               {uint32_t(positions), uint32_t(queries), uint32_t(dim), classes, uint32_t(proposal_scores->ne[0]),
                uint32_t(selected_stride)},
               {positions, 1, 1}, {proposals, proposal_scores}, nullptr, GGML_TYPE_F16, selected_stride, queries);

    // The embedding consists of the sines and cosines of the four box parameters
    const int frequencies = static_cast<int>(model_.tensor("dec.sin_freq")->ne[0]) * 4;
    const int embedding = frequencies * 2;
    const int box_rows = groups(queries * 8, embedding);  // The boxes are stored behind the embeddings
    model_.tensor("dec.cos_freq", {frequencies / 4});
    model_.tensor("prop.anchor_center", {2, positions});
    model_.tensor("prop.anchor_size", {2, positions});
    model_.tensor("query.ref_offset", {2, queries});
    model_.tensor("query.ref_scale", {2, queries});
    const Tensor delta = mlp("prop.box", selected, queries);
    const Tensor reference = kernel(
        LAYOUT_SHADER(reference), "reference", kLocalSize,
        {uint32_t(selected_stride), uint32_t(delta->ne[0]), uint32_t(frequencies / 4), uint32_t(queries),
         uint32_t(dim)},
        {queries, 1, 1},
        {selected, delta, vector({"prop.anchor_center"}), vector({"prop.anchor_size"}), vector({"query.ref_offset"}),
         vector({"query.ref_scale"}), vector({"dec.sin_freq"}), vector({"dec.cos_freq"})},
        nullptr, GGML_TYPE_F16, embedding, queries + box_rows);
    Linear ref0{{"dec.ref.0"}, reference, queries, embedding};
    ref0.x_rows = queries;
    ref0.activation = Linear::kRelu;
    const Tensor position = linear({{"dec.ref.1"}, linear(ref0), queries, dim});

    // The content of the queries is constant, and it is used as half precision input of the first layer
    const Tensor content = model_.tensor("query.content", {dim, queries});
    std::vector<ggml_fp16_t> content_data(ggml_nelements(content));
    ggml_fp32_to_fp16_row(static_cast<const float*>(content->data), content_data.data(), ggml_nelements(content));
    Tensor x = constant(GGML_TYPE_F16, dim, queries, "query.content", content_data.data());
    to_panels(x);

    for (int i = 0; i < model_.decoder_layers; ++i) {
      const std::string layer = "dec." + std::to_string(i) + ".";
      Linear qk{{layer + "self.q", layer + "self.k"}, x, queries, dim};
      qk.second = position;
      const Tensor v = i == 0 ? attention_values(layer + "self.v") : linear({{layer + "self.v"}, x, queries, dim});
      const Tensor attended = attention(layer + "self", linear(qk), v, 0, dim, model_.self_heads, queries, 1,
                                        model_.decoder_attention_scale);
      Linear self_out{{layer + "self.out"}, attended, queries, dim};
      self_out.residual = x;
      x = norm({layer + "norm1", linear(self_out), queries, dim, eps});

      Linear sampling{{layer + "cross.offsets", layer + "cross.weights"}, x, queries, dim};
      sampling.second = position;
      const Tensor sampling_result = linear(sampling);
      const Tensor sampled =
          kernel(LAYOUT_SHADER(deformable), layer + "deformable", kLocalSize,
                 {uint32_t(model_.cross_heads), uint32_t(model_.cross_points), uint32_t(dim), uint32_t(grid),
                  uint32_t(sampling_result->ne[0]), uint32_t(embedding), uint32_t(queries)},
                 {queries, 1, 1}, {sampling_result, reference, cross_values[i]}, nullptr, GGML_TYPE_F16, dim, queries);
      Linear cross_out{{layer + "cross.out"}, sampled, queries, dim};
      cross_out.residual = x;
      x = norm({layer + "norm2", linear(cross_out), queries, dim, eps});

      Linear fc1{{layer + "fc1"}, x, queries, dim};
      fc1.activation = Linear::kRelu;
      const Tensor h = linear(fc1);
      Linear fc2{{layer + "fc2"}, h, queries, static_cast<int>(h->ne[0])};
      fc2.residual = x;
      x = norm({layer + "norm3", linear(fc2), queries, dim, eps});
    }
    x = norm({"dec.norm", x, queries, dim, eps});
    const Tensor final_scores = linear({{"head.class"}, x, queries, dim});
    const Tensor final_delta = mlp("head.box", x, queries);
    output = kernel(LAYOUT_SHADER(detections), "detections", kLocalSize,
                    {uint32_t(queries), classes, uint32_t(final_scores->ne[0]), uint32_t(embedding)},
                    {groups(queries, kLocalSize), 1, 1}, {final_delta, final_scores, reference}, output);
  }

  void line_head(Tensor features, Tensor& output) {
    const int grid = model_.grid();
    const int size = model_.mask_size();
    const int pixels = size * size;
    const int channels = model_.decoder_dim;
    require(channels % static_cast<int>(4 * kLocalSize) == 0, "unsupported number of channels of the line head");
    require(size % 4 == 0, "unsupported size of the line mask");
    require(model_.line_upscale % 2 == 0, "odd upscaling factor of the line head");
    Tensor x = kernel(LAYOUT_SHADER(upsample), "upsample", kLocalSize,
                      {uint32_t(channels), uint32_t(grid), uint32_t(model_.line_upscale)}, {grid + 1, grid + 1, 1},
                      {features}, nullptr, GGML_TYPE_F16, channels, pixels);
    for (int i = 0; i < model_.line_blocks; ++i) {
      const std::string block = "line." + std::to_string(i) + ".";
      const Tensor h = kernel(LAYOUT_SHADER(depthwise), block + "dw", uint32_t(channels / 4),
                              {uint32_t(size), bits(model_.encoder_eps)}, {size / 4, size / 4, 1},
                              {x, depthwise_weight(block + "dw.weight", channels), vector({block + "dw.bias"}),
                               vector({block + "norm.weight"}), vector({block + "norm.bias"})},
                              nullptr, GGML_TYPE_F16, channels, pixels);
      Linear pw{{block + "pw"}, h, pixels, channels};
      pw.activation = Linear::kGelu;
      pw.residual = x;
      x = linear(pw);
    }
    output =
        kernel(LAYOUT_SHADER(mask), "mask", kLocalSize, {uint32_t(channels), uint32_t(mask_offset()), uint32_t(pixels)},
               {pixels, 1, 1}, {x, matrix({"line.out.weight"}, channels), vector({"line.out.bias"})}, output);
  }

  void build() {
    const Tensor features = projector(encoder());
    Tensor results =
        ggml_new_tensor_1d(context_.get(), GGML_TYPE_F32, mask_offset() + model_.mask_size() * model_.mask_size());
    const Tensor output_memory = results;
    ggml_set_output(output_memory);
    line_head(features, results);
    detection_head(features, results);

    ggml_cgraph* graph = ggml_new_graph_custom(context_.get(), kMaxNodes, false);
    ggml_build_forward_expand(graph, results);
    upload_weights();
    allocator_.reset(ggml_gallocr_new(ggml_backend_get_default_buffer_type(backend_.get())));
    if (!allocator_ || !ggml_gallocr_alloc_graph(allocator_.get(), graph)) {
      throw std::runtime_error("could not allocate memory for the intermediate results");
    }
    program_.reset(ggml_vk_program_create(backend_.get(), graph, input_, output_memory, image_));
    if (!program_) {
      throw std::runtime_error("could not create the Vulkan program");
    }
  }

  RfdetrModel model_;
  BackendPtr backend_;
  ggml_vk_device_caps caps_{};
  std::string description_;
  std::string variant_;
  bool cooperative_{false};
  bool panels_{false};  ///< Memory layout of the matrices, see common.glsl
  Shader linear_{};
  Shader linear_extra_{};
  Shader linear_split_{};
  Shader linear_extra_split_{};
  Shader linear_flexible_{};
  Shader linear_extra_flexible_{};
  Shader attention_flexible_{};
  bool flexible_{false};
  Shader attention_{};
  Shader linear_panels_{};
  Shader linear_extra_panels_{};
  Shader attention_panels_{};

  ContextPtr weight_context_;
  BufferPtr weight_buffer_;
  std::vector<Upload> uploads_;

  std::deque<ggml_vk_kernel> kernels_;
  ContextPtr context_;
  AllocatorPtr allocator_;
  Tensor image_{nullptr};
  Tensor input_{nullptr};  ///< ImageLayout

  bool has_image_{false};
  ImageMemory memory_;  ///< Memory that was provided with the most recent image
  bool memory_is_shared_{false};
  size_t memory_offset_{0};  ///< Position of this memory in the binding of the shader
  void* copy_{nullptr};      ///< Memory for copies of images, owned by the program
  size_t copy_size_{0};
  ProgramPtr program_;  ///< Has to be destroyed before the memory of the image
};

}  // namespace

std::unique_ptr<RfdetrEngine> create_vulkan_engine(const RfdetrModel& model, ggml_backend_dev_t device) {
  return std::make_unique<VulkanEngine>(model, device);
}

}  // namespace bitbots_vision
