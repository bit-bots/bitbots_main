#include <bitbots_vision/rfdetr_engine.hpp>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <thread>

#include "ggml_utils.hpp"

namespace bitbots_vision {

namespace {

using Tensor = ggml_tensor*;

constexpr size_t kMaxNodes = 4096;

class GraphEngine : public RfdetrEngine {
 public:
  GraphEngine(const RfdetrModel& model, ggml_backend_dev_t device)
      : model_(model),
        backend_(make_backend(device)),
        context_(make_context(kMaxNodes, kMaxNodes)),
        preprocessor_(model.image_size, model.patch_size, model.windows),
        description_(std::string(ggml_backend_dev_description(device)) + " (generic ggml graph)") {
    if (ggml_backend_dev_type(device) == GGML_BACKEND_DEVICE_TYPE_CPU) {
      auto* set_threads = reinterpret_cast<ggml_backend_set_n_threads_t>(
          ggml_backend_reg_get_proc_address(ggml_backend_dev_backend_reg(device), "ggml_backend_set_n_threads"));
      const unsigned threads = std::thread::hardware_concurrency();
      if (set_threads != nullptr && threads > 1) {
        set_threads(backend_.get(), static_cast<int>(threads / 2));  // Hyper-threading doesn't help here
      }
    }
    upload_weights();
    build();
  }

  void set_image(const ImageView& image, const ImageMemory& memory) override {
    if (!image.valid()) {
      throw std::invalid_argument("the image is invalid");
    }
    preprocessor_.write_patches(image, input_data_.data());
    uses_image_memory_ = memory.owner != nullptr;
    has_image_ = true;
  }

  /// The preprocessing on the CPU never copies the image, it only writes the resulting patches to its own memory
  bool uses_image_memory() const override { return uses_image_memory_; }

  void run() override {
    if (!has_image_) {
      throw std::logic_error("there is no image to process");
    }
    ggml_backend_tensor_set(input_, input_data_.data(), 0, ggml_nbytes(input_));
    const ggml_status status = ggml_backend_graph_compute(backend_.get(), graph_);
    if (status != GGML_STATUS_SUCCESS) {
      throw std::runtime_error(std::string("inference failed: ") + ggml_status_to_string(status));
    }
    download(boxes_, boxes_data_);
    download(scores_, scores_data_);
    download(mask_, mask_data_);
  }

  const float* boxes() const override { return boxes_data_.data(); }
  const float* scores() const override { return scores_data_.data(); }
  const float* mask() const override { return mask_data_.data(); }
  std::string description() const override { return description_; }

 private:
  static void download(Tensor tensor, std::vector<float>& data) {
    data.resize(ggml_nelements(tensor));
    ggml_backend_tensor_get(tensor, data.data(), 0, ggml_nbytes(tensor));
  }

  void upload_weights() {
    weight_context_ = make_context(model_.tensors().size());
    for (const auto& [name, host] : model_.tensors()) {
      ggml_set_name(ggml_dup_tensor(weight_context_.get(), host), name.c_str());
    }
    weight_buffer_.reset(ggml_backend_alloc_ctx_tensors(weight_context_.get(), backend_.get()));
    if (!weight_buffer_) {
      throw std::runtime_error("could not allocate memory for the weights");
    }
    for (const auto& [name, host] : model_.tensors()) {
      upload(ggml_get_tensor(weight_context_.get(), name.c_str()), host->data);
    }
  }

  Tensor weight(const std::string& name) {
    model_.tensor(name);  // Reports missing tensors
    return ggml_get_tensor(weight_context_.get(), name.c_str());
  }

  Tensor linear(Tensor x, const std::string& name) {
    return ggml_add(c(), ggml_mul_mat(c(), weight(name + ".weight"), x), weight(name + ".bias"));
  }

  Tensor norm(Tensor x, const std::string& name, float eps) {
    return ggml_add(c(), ggml_mul(c(), ggml_norm(c(), x, eps), weight(name + ".weight")), weight(name + ".bias"));
  }

  /// Three linear layers with ReLU activations
  Tensor mlp(Tensor x, const std::string& name) {
    x = ggml_relu(c(), linear(x, name + ".0"));
    x = ggml_relu(c(), linear(x, name + ".1"));
    return linear(x, name + ".2");
  }

  /// Changes the order of the dimensions and makes the result contiguous
  Tensor permute(Tensor x, int a, int b, int d) { return ggml_cont(c(), ggml_permute(c(), x, a, b, d, 3)); }

  /// The inputs have the shape [head dim, tokens, heads, windows]. ggml's flash attention isn't used, because it
  /// accumulates with half precision on some devices.
  Tensor attention(Tensor q, Tensor k, Tensor v, float scale) {
    const Tensor weights = ggml_soft_max_ext(c(), ggml_mul_mat(c(), k, q), nullptr, scale, 0.0f);
    Tensor out = ggml_mul_mat(c(), ggml_cont(c(), ggml_transpose(c(), v)), weights);
    out = ggml_permute(c(), out, 0, 2, 1, 3);
    return ggml_cont_3d(c(), out, out->ne[0] * out->ne[1], out->ne[2], out->ne[3]);
  }

  /// Returns the x and y component (first = 0) or the width and height (first = 2) of boxes
  Tensor pair(Tensor boxes, int first) {
    return ggml_view_2d(c(), boxes, 2, boxes->ne[1], boxes->nb[1], first * ggml_element_size(boxes));
  }

  Tensor encoder() {
    const float eps = model_.encoder_eps;
    const int dim = model_.encoder_dim;
    input_ = ggml_new_tensor_3d(c(), GGML_TYPE_F16, model_.patch_values(), model_.tokens_per_window(),
                                model_.window_count());
    ggml_set_input(input_);
    Tensor x = ggml_add(c(), ggml_mul_mat(c(), weight("enc.patch.weight"), input_), weight("enc.embedding"));
    Tensor features = nullptr;
    for (int i = 0; i < model_.encoder_layers; ++i) {
      const std::string layer = "enc." + std::to_string(i) + ".";
      const int count = model_.is_global(i) ? 1 : model_.window_count();
      const int tokens = model_.tokens() / count;
      const int heads = model_.encoder_heads;
      Tensor h = ggml_reshape_3d(c(), norm(x, layer + "norm1", eps), dim, tokens, count);
      const Tensor qkv = linear(h, layer + "qkv");
      const auto part = [&](int index) {
        const Tensor view = ggml_view_4d(c(), qkv, dim / heads, heads, tokens, count, qkv->nb[0] * dim / heads,
                                         qkv->nb[1], qkv->nb[2], index * dim * qkv->nb[0]);
        return ggml_permute(c(), view, 0, 2, 1, 3);
      };
      h = linear(attention(part(0), part(1), part(2), model_.encoder_attention_scale), layer + "attn_out");
      h = ggml_reshape_3d(c(), h, dim, x->ne[1], x->ne[2]);
      x = ggml_add(c(), ggml_mul(c(), h, weight(layer + "scale1")), x);
      h = ggml_gelu_erf(c(), linear(norm(x, layer + "norm2", eps), layer + "fc1"));
      x = ggml_add(c(), ggml_mul(c(), linear(h, layer + "fc2"), weight(layer + "scale2")), x);
      for (const int feature_layer : model_.feature_layers) {
        if (feature_layer == i) {
          const Tensor feature = norm(x, "enc.norm", eps);
          features = features != nullptr ? ggml_concat(c(), features, feature, 0) : feature;
        }
      }
    }
    return features;
  }

  /// Returns the feature map [channels, x, y]
  Tensor projector(Tensor x) {
    const float eps = model_.encoder_eps;
    const int grid = model_.grid();
    const int size = grid / model_.windows;
    x = ggml_silu(c(), norm(ggml_mul_mat(c(), weight("proj.cv1.weight"), x), "proj.cv1.norm", eps));
    const int64_t channels = x->ne[0];
    // Remove the class tokens and the windows
    x = ggml_view_4d(c(), x, channels * size, size, model_.windows, model_.windows, x->nb[1] * size, x->nb[2],
                     x->nb[2] * model_.windows, x->nb[1]);
    x = ggml_cont_3d(c(), ggml_permute(c(), x, 0, 2, 1, 3), channels, grid, grid);

    Tensor all = x;
    Tensor block = ggml_view_3d(c(), x, channels / 2, grid, grid, x->nb[1], x->nb[2], channels / 2 * x->nb[0]);
    for (int i = 0; i < model_.projector_blocks; ++i) {
      for (const char* conv : {"cv1", "cv2"}) {
        const std::string name = "proj." + std::to_string(i) + "." + conv + ".";
        block = ggml_conv_2d_direct(c(), weight(name + "weight"), permute(block, 2, 0, 1), 1, 1, 1, 1, 1, 1);
        block = ggml_silu(c(), norm(permute(block, 1, 2, 0), name + "norm", eps));
      }
      all = ggml_concat(c(), all, block, 0);
    }
    x = ggml_silu(c(), norm(ggml_mul_mat(c(), weight("proj.cv2.weight"), all), "proj.cv2.norm", eps));
    return norm(x, "proj.norm", eps);
  }

  /// Samples the values at multiple points per head and sums them up. All inputs and the result are per query.
  Tensor deformable(Tensor values, Tensor offsets, Tensor weights, Tensor center, Tensor size) {
    const int heads = model_.cross_heads;
    const int points = model_.cross_points;
    const int samples = heads * points;
    const int queries = model_.queries;
    const int grid = model_.grid();
    const int border = grid + 2;
    const int dim = model_.decoder_dim;

    offsets = ggml_reshape_3d(c(), offsets, 2, samples, queries);
    weights = ggml_soft_max(c(), ggml_reshape_3d(c(), weights, points, heads, queries));
    weights = ggml_reshape_3d(c(), weights, 1, samples, queries);
    size = ggml_scale(c(), ggml_reshape_3d(c(), size, 2, 1, queries), 0.5f / static_cast<float>(points));
    Tensor location = ggml_add(c(), ggml_mul(c(), offsets, size), ggml_reshape_3d(c(), center, 2, 1, queries));
    location = ggml_scale_bias(c(), location, static_cast<float>(grid), -0.5f);
    const Tensor corner = ggml_floor(c(), location);
    const Tensor fraction = ggml_sub(c(), location, corner);
    const auto component = [&](Tensor x, int index) {
      return ggml_cont(c(), ggml_view_3d(c(), x, 1, samples, queries, x->nb[1], x->nb[2], index * x->nb[0]));
    };

    // Everything outside of the feature map is zero, so positions are clamped to a border of zeros
    values = ggml_pad_ext(c(), ggml_reshape_3d(c(), values, dim, grid, grid), 0, 0, 1, 1, 1, 1, 0, 0);
    values = ggml_reshape_2d(c(), values, dim / heads, static_cast<int64_t>(heads) * border * border);
    const auto head_index = ggml_reshape_2d(c(), ggml_arange(c(), 0, static_cast<float>(heads), 1), 1, heads);
    const Tensor head =
        ggml_reshape_3d(c(), ggml_cont(c(), ggml_repeat_4d(c(), head_index, points, heads, 1, 1)), 1, samples, 1);

    Tensor sum = nullptr;
    for (int dy = 0; dy < 2; ++dy) {
      for (int dx = 0; dx < 2; ++dx) {
        const auto position = [&](int index, int delta) {
          const Tensor shifted = ggml_scale_bias(c(), component(corner, index), 1.0f, static_cast<float>(1 + delta));
          return ggml_clamp(c(), shifted, 0.0f, static_cast<float>(border - 1));
        };
        const auto factor = [&](int index, int delta) {
          const Tensor f = component(fraction, index);
          return delta == 1 ? f : ggml_scale_bias(c(), f, -1.0f, 1.0f);
        };
        Tensor row = ggml_add(c(), ggml_scale(c(), position(1, dy), static_cast<float>(border)), position(0, dx));
        row = ggml_add(c(), ggml_scale(c(), row, static_cast<float>(heads)), head);
        row = ggml_cast(c(), ggml_reshape_1d(c(), row, static_cast<int64_t>(samples) * queries), GGML_TYPE_I32);
        Tensor sample = ggml_reshape_3d(c(), ggml_get_rows(c(), values, row), dim / heads, samples, queries);
        const Tensor factors = ggml_mul(c(), ggml_mul(c(), factor(0, dx), factor(1, dy)), weights);
        sample = ggml_mul(c(), sample, factors);
        sum = sum != nullptr ? ggml_add(c(), sum, sample) : sample;
      }
    }
    sum = ggml_reshape_4d(c(), sum, dim / heads, points, heads, queries);
    Tensor result = nullptr;
    for (int p = 0; p < points; ++p) {
      const Tensor point =
          ggml_view_4d(c(), sum, dim / heads, 1, heads, queries, sum->nb[1], sum->nb[2], sum->nb[3], p * sum->nb[1]);
      result = result != nullptr ? ggml_add(c(), result, point) : point;
    }
    return ggml_reshape_2d(c(), result, dim, queries);
  }

  void detection_head(Tensor memory) {
    const float eps = model_.decoder_eps;
    const int dim = model_.decoder_dim;
    const int queries = model_.queries;
    const int64_t classes = model_.class_count();
    memory = ggml_reshape_2d(c(), memory, dim, memory->ne[1] * memory->ne[2]);

    // Select the proposals with the highest class score
    const Tensor proposals = norm(linear(memory, "prop.proj"), "prop.norm", eps);
    const Tensor proposal_scores = linear(proposals, "prop.class");
    const Tensor best =
        ggml_pool_2d(c(), ggml_reshape_3d(c(), proposal_scores, classes, proposal_scores->ne[1], 1), GGML_OP_POOL_MAX,
                     static_cast<int>(classes), 1, static_cast<int>(classes), 1, 0, 0);
    const Tensor order = ggml_argsort(c(), ggml_reshape_1d(c(), best, proposal_scores->ne[1]), GGML_SORT_ORDER_DESC);
    const Tensor selected = ggml_view_1d(c(), order, queries, 0);
    Tensor delta = mlp(proposals, "prop.box");
    Tensor center =
        ggml_add(c(), ggml_mul(c(), pair(delta, 0), weight("prop.anchor_size")), weight("prop.anchor_center"));
    Tensor size = ggml_mul(c(), ggml_exp(c(), pair(delta, 2)), weight("prop.anchor_size"));
    center = ggml_get_rows(c(), center, selected);
    size = ggml_get_rows(c(), size, selected);
    center = ggml_add(c(), ggml_mul(c(), size, weight("query.ref_offset")), center);
    size = ggml_mul(c(), size, weight("query.ref_scale"));

    // Sine embedding of the reference boxes
    const Tensor references =
        ggml_reshape_2d(c(), ggml_concat(c(), center, size, 0), 1, static_cast<int64_t>(queries) * 4);
    const auto angles = [&](const std::string& name) {
      const Tensor frequencies = weight(name);
      return ggml_mul_mat(c(), ggml_reshape_2d(c(), frequencies, 1, frequencies->ne[0]), references);
    };
    const Tensor sine = ggml_sin(c(), angles("dec.sin_freq"));
    const Tensor cosine = ggml_cos(c(), angles("dec.cos_freq"));
    const Tensor embedding = ggml_concat(c(), ggml_reshape_2d(c(), sine, sine->ne[0] * 4, queries),
                                         ggml_reshape_2d(c(), cosine, cosine->ne[0] * 4, queries), 0);
    const Tensor position = linear(ggml_relu(c(), linear(embedding, "dec.ref.0")), "dec.ref.1");

    Tensor x = weight("query.content");
    for (int i = 0; i < model_.decoder_layers; ++i) {
      const std::string layer = "dec." + std::to_string(i) + ".";
      const auto split = [&](Tensor t) {
        return ggml_permute(c(), ggml_reshape_3d(c(), t, dim / model_.self_heads, model_.self_heads, queries), 0, 2, 1,
                            3);
      };
      Tensor h = ggml_add(c(), position, x);
      const Tensor values = i == 0 ? weight(layer + "self.v") : split(linear(x, layer + "self.v"));
      h = attention(split(linear(h, layer + "self.q")), split(linear(h, layer + "self.k")), values,
                    model_.decoder_attention_scale);
      x = norm(ggml_add(c(), linear(h, layer + "self.out"), x), layer + "norm1", eps);
      h = ggml_add(c(), x, position);
      h = deformable(linear(memory, layer + "cross.v"), linear(h, layer + "cross.offsets"),
                     linear(h, layer + "cross.weights"), center, size);
      x = norm(ggml_add(c(), linear(h, layer + "cross.out"), x), layer + "norm2", eps);
      h = linear(ggml_relu(c(), linear(x, layer + "fc1")), layer + "fc2");
      x = norm(ggml_add(c(), h, x), layer + "norm3", eps);
    }
    x = norm(x, "dec.norm", eps);
    scores_ = linear(x, "head.class");
    delta = mlp(x, "head.box");
    boxes_ = ggml_concat(c(), ggml_add(c(), ggml_mul(c(), pair(delta, 0), size), center),
                         ggml_mul(c(), ggml_exp(c(), pair(delta, 2)), size), 0);
  }

  void line_head(Tensor features) {
    const int size = model_.mask_size();
    Tensor x = permute(features, 2, 0, 1);
    x = ggml_interpolate(c(), x, size, size, x->ne[2], 1, GGML_SCALE_MODE_BILINEAR);
    for (int i = 0; i < model_.line_blocks; ++i) {
      const std::string block = "line." + std::to_string(i) + ".";
      Tensor h = ggml_conv_2d_dw_direct(c(), weight(block + "dw.weight"), x, 1, 1, 1, 1, 1, 1);
      h = ggml_add(c(), permute(h, 1, 2, 0), weight(block + "dw.bias"));
      h = ggml_gelu_erf(c(), linear(norm(h, block + "norm", model_.encoder_eps), block + "pw"));
      x = ggml_add(c(), permute(h, 2, 0, 1), x);
    }
    mask_ = linear(permute(x, 1, 2, 0), "line.out");
  }

  void build() {
    const Tensor features = projector(encoder());
    detection_head(features);
    line_head(features);

    graph_ = ggml_new_graph_custom(c(), kMaxNodes, false);
    for (Tensor output : {boxes_, scores_, mask_}) {
      ggml_set_output(output);
      ggml_build_forward_expand(graph_, output);
    }
    for (int i = 0; i < ggml_graph_n_nodes(graph_); ++i) {
      if (!ggml_backend_supports_op(backend_.get(), ggml_graph_node(graph_, i))) {
        throw std::runtime_error(std::string("the device does not support the operation ") +
                                 ggml_op_desc(ggml_graph_node(graph_, i)));
      }
    }
    allocator_.reset(ggml_gallocr_new(ggml_backend_get_default_buffer_type(backend_.get())));
    if (!allocator_ || !ggml_gallocr_alloc_graph(allocator_.get(), graph_)) {
      throw std::runtime_error("could not allocate memory for the intermediate results");
    }
    input_data_.assign(ggml_nelements(input_), 0);
  }

  ggml_context* c() { return context_.get(); }

  RfdetrModel model_;
  BackendPtr backend_;
  ContextPtr weight_context_;
  BufferPtr weight_buffer_;
  ContextPtr context_;
  processing::PatchPreprocessor preprocessor_;
  bool has_image_{false};
  bool uses_image_memory_{false};
  AllocatorPtr allocator_;
  ggml_cgraph* graph_{nullptr};
  std::string description_;

  Tensor input_{nullptr};
  Tensor boxes_{nullptr};
  Tensor scores_{nullptr};
  Tensor mask_{nullptr};
  std::vector<uint16_t> input_data_;
  std::vector<float> boxes_data_;
  std::vector<float> scores_data_;
  std::vector<float> mask_data_;
};

}  // namespace

std::unique_ptr<RfdetrEngine> create_graph_engine(const RfdetrModel& model, ggml_backend_dev_t device) {
  return std::make_unique<GraphEngine>(model, device);
}

}  // namespace bitbots_vision
