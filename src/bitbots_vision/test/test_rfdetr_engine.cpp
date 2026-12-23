#include <ggml-backend.h>
#include <ggml.h>
#include <gguf.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <bitbots_vision/rfdetr_engine.hpp>
#include <bitbots_vision/rfdetr_handler.hpp>
#include <bitbots_vision/rfdetr_model.hpp>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <opencv2/core.hpp>
#include <random>
#include <string>
#include <vector>

using namespace bitbots_vision;

namespace {

/// Writes a small model with random weights, which has the same structure as the real one
class ModelWriter {
 public:
  static constexpr int kDim = 64;  // Encoder
  static constexpr int kHeads = 2;
  static constexpr int kDecoderDim = 128;
  static constexpr int kFeedForwardDim = 1024;  // Large enough to split the inputs on devices with many cores
  static constexpr int kGrid = 12;
  static constexpr int kPatch = 16;
  static constexpr int kWindows = 2;
  static constexpr int kClasses = 5;
  static constexpr int kPositions = kGrid * kGrid;
  /// The proposals of random models have almost identical scores, so their order depends on rounding errors. The
  /// results are comparable nevertheless, because all proposals are selected and all queries have the same constants.
  static constexpr int kQueries = kPositions;

  explicit ModelWriter(int queries = kQueries)
      : queries_(queries), context_(ggml_init({size_t{64} << 20, nullptr, false})), file_(gguf_init_empty()) {}
  ~ModelWriter() {
    gguf_free(file_);
    ggml_free(context_);
  }
  ModelWriter(const ModelWriter&) = delete;
  ModelWriter& operator=(const ModelWriter&) = delete;

  gguf_context* file() { return file_; }

  /// Changes a tensor before it is written, the values of all tensors are zero then
  std::function<void(const std::string& name, ggml_type& type, std::vector<int64_t>& shape)> modify;

  void write(const std::string& path) {
    gguf_set_val_str(file_, "general.architecture", "rfdetr");
    gguf_set_val_u32(file_, "rfdetr.format_version", 1);
    const char* classes[kClasses] = {"ball", "goalpost", "obstacle", "robot", "unknown"};
    gguf_set_arr_str(file_, "rfdetr.classes", classes, kClasses);
    const std::vector<std::pair<const char*, uint32_t>> integers = {
        {"image_size", kGrid * kPatch}, {"patch_size", kPatch},    {"window_count", kWindows},
        {"encoder.layers", 3},          {"encoder.heads", kHeads}, {"projector.blocks", 2},
        {"decoder.layers", 2},          {"decoder.self_heads", 2}, {"decoder.cross_heads", 4},
        {"decoder.cross_points", 2},    {"line.blocks", 1},        {"line.upscale", 4}};
    for (const auto& [key, value] : integers) {
      gguf_set_val_u32(file_, (std::string("rfdetr.") + key).c_str(), value);
    }
    const int32_t global_layers[] = {1};
    const int32_t feature_layers[] = {0, 2};
    gguf_set_arr_data(file_, "rfdetr.encoder.global_layers", GGUF_TYPE_INT32, global_layers, 1);
    gguf_set_arr_data(file_, "rfdetr.encoder.feature_layers", GGUF_TYPE_INT32, feature_layers, 2);
    gguf_set_val_f32(file_, "rfdetr.encoder.attention_scale", 1.0f / std::sqrt(32.0f));
    gguf_set_val_f32(file_, "rfdetr.decoder.attention_scale", 1.0f / std::sqrt(64.0f));
    gguf_set_val_f32(file_, "rfdetr.encoder.norm_eps", 1e-6f);
    gguf_set_val_f32(file_, "rfdetr.decoder.norm_eps", 1e-5f);
    add_tensors();
    if (!gguf_write_to_file(file_, path.c_str(), false)) {
      throw std::runtime_error("could not write " + path);
    }
  }

 private:
  void tensor(const std::string& name, ggml_type type, std::vector<int64_t> shape, float scale, float offset = 0.0f) {
    if (modify) {
      modify(name, type, shape);
    }
    ggml_tensor* t = ggml_new_tensor(context_, type, static_cast<int>(shape.size()), shape.data());
    ggml_set_name(t, name.c_str());
    if (modify) {
      std::memset(t->data, 0, ggml_nbytes(t));
      gguf_add_tensor(file_, t);
      return;
    }
    std::normal_distribution<float> distribution(offset, scale);
    for (int64_t i = 0; i < ggml_nelements(t); ++i) {
      const float value = distribution(random_);
      if (type == GGML_TYPE_F16) {
        static_cast<ggml_fp16_t*>(t->data)[i] = ggml_fp32_to_fp16(value);
      } else {
        static_cast<float*>(t->data)[i] = value;
      }
    }
    gguf_add_tensor(file_, t);
  }

  /// Replaces all rows of the most recent tensor with the first one
  void repeat_first_row() {
    ggml_tensor* t = ggml_get_tensor(context_, gguf_get_tensor_name(file_, gguf_get_n_tensors(file_) - 1));
    auto* data = static_cast<char*>(t->data);
    for (int64_t i = 0; i < ggml_nrows(t); ++i) {
      std::memmove(data + i * t->nb[1], data + i / t->ne[1] * t->nb[2], t->nb[1]);
    }
  }

  void matrix(const std::string& name, int inputs, int outputs) {
    tensor(name + ".weight", GGML_TYPE_F16, {inputs, outputs}, 1.0f / std::sqrt(static_cast<float>(inputs)));
  }

  void linear(const std::string& name, int inputs, int outputs) {
    matrix(name, inputs, outputs);
    tensor(name + ".bias", GGML_TYPE_F32, {outputs}, 0.1f);
  }

  void norm(const std::string& name, int channels) {
    tensor(name + ".weight", GGML_TYPE_F32, {channels}, 0.1f, 1.0f);
    tensor(name + ".bias", GGML_TYPE_F32, {channels}, 0.1f);
  }

  void mlp(const std::string& name) {
    linear(name + ".0", kDecoderDim, kDecoderDim);
    linear(name + ".1", kDecoderDim, kDecoderDim);
    linear(name + ".2", kDecoderDim, 4);
  }

  void add_tensors() {
    matrix("enc.patch", kPatch * kPatch * 3, kDim);
    const int windows = kWindows * kWindows;
    tensor("enc.embedding", GGML_TYPE_F32, {kDim, kPositions / windows + 1, windows}, 0.5f);
    for (int i = 0; i < 3; ++i) {
      const std::string layer = "enc." + std::to_string(i) + ".";
      norm(layer + "norm1", kDim);
      linear(layer + "qkv", kDim, kDim * 3);
      linear(layer + "attn_out", kDim, kDim);
      tensor(layer + "scale1", GGML_TYPE_F32, {kDim}, 0.1f, 0.5f);
      norm(layer + "norm2", kDim);
      linear(layer + "fc1", kDim, kDim * 4);
      linear(layer + "fc2", kDim * 4, kDim);
      tensor(layer + "scale2", GGML_TYPE_F32, {kDim}, 0.1f, 0.5f);
    }
    norm("enc.norm", kDim);

    matrix("proj.cv1", kDim * 2, kDecoderDim);
    norm("proj.cv1.norm", kDecoderDim);
    const int half = kDecoderDim / 2;
    for (int i = 0; i < 2; ++i) {
      for (const char* conv : {"cv1", "cv2"}) {
        const std::string name = "proj." + std::to_string(i) + "." + conv;
        tensor(name + ".weight", GGML_TYPE_F16, {3, 3, half, half}, 1.0f / std::sqrt(9.0f * half));
        norm(name + ".norm", half);
      }
    }
    matrix("proj.cv2", kDecoderDim + 2 * half, kDecoderDim);
    norm("proj.cv2.norm", kDecoderDim);
    norm("proj.norm", kDecoderDim);

    linear("prop.proj", kDecoderDim, kDecoderDim);
    norm("prop.norm", kDecoderDim);
    linear("prop.class", kDecoderDim, kClasses);
    mlp("prop.box");
    tensor("prop.anchor_center", GGML_TYPE_F32, {2, kPositions}, 0.2f, 0.5f);
    tensor("prop.anchor_size", GGML_TYPE_F32, {2, kPositions}, 0.01f, 0.1f);
    tensor("query.ref_offset", GGML_TYPE_F32, {2, queries_}, 0.1f);
    repeat_first_row();
    tensor("query.ref_scale", GGML_TYPE_F32, {2, queries_}, 0.1f, 1.0f);
    repeat_first_row();
    tensor("query.content", GGML_TYPE_F32, {kDecoderDim, queries_}, 0.5f);
    repeat_first_row();

    const int frequencies = kDecoderDim / 4;
    tensor("dec.sin_freq", GGML_TYPE_F32, {frequencies}, 2.0f);
    tensor("dec.cos_freq", GGML_TYPE_F32, {frequencies}, 2.0f);
    linear("dec.ref.0", frequencies * 8, kDecoderDim);
    linear("dec.ref.1", kDecoderDim, kDecoderDim);
    for (int i = 0; i < 2; ++i) {
      const std::string layer = "dec." + std::to_string(i) + ".";
      linear(layer + "self.q", kDecoderDim, kDecoderDim);
      linear(layer + "self.k", kDecoderDim, kDecoderDim);
      if (i == 0) {
        tensor(layer + "self.v", GGML_TYPE_F16, {kDecoderDim / 2, queries_, 2}, 0.5f);
        repeat_first_row();
      } else {
        linear(layer + "self.v", kDecoderDim, kDecoderDim);
      }
      linear(layer + "self.out", kDecoderDim, kDecoderDim);
      linear(layer + "cross.offsets", kDecoderDim, 4 * 2 * 2);
      linear(layer + "cross.weights", kDecoderDim, 4 * 2);
      linear(layer + "cross.v", kDecoderDim, kDecoderDim);
      linear(layer + "cross.out", kDecoderDim, kDecoderDim);
      linear(layer + "fc1", kDecoderDim, kFeedForwardDim);
      linear(layer + "fc2", kFeedForwardDim, kDecoderDim);
      for (int j = 1; j <= 3; ++j) {
        norm(layer + "norm" + std::to_string(j), kDecoderDim);
      }
    }
    norm("dec.norm", kDecoderDim);
    linear("head.class", kDecoderDim, kClasses);
    mlp("head.box");
    tensor("line.0.dw.weight", GGML_TYPE_F16, {3, 3, 1, kDecoderDim}, 0.3f);
    tensor("line.0.dw.bias", GGML_TYPE_F32, {kDecoderDim}, 0.1f);
    norm("line.0.norm", kDecoderDim);
    linear("line.0.pw", kDecoderDim, kDecoderDim);
    linear("line.out", kDecoderDim, 1);
  }

  int queries_;
  ggml_context* context_;
  gguf_context* file_;
  std::mt19937 random_{42};
};

class RfdetrEngineTest : public ::testing::Test {
 protected:
  void SetUp() override {
    directory_ = std::filesystem::path(::testing::TempDir()) /
                 (std::string("rfdetr_") + ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::create_directories(directory_ / "gguf");
    path_ = (directory_ / "gguf" / "rfdetr.gguf").string();
  }
  void TearDown() override { std::filesystem::remove_all(directory_); }

  std::string write_model() {
    ModelWriter().write(path_);
    return path_;
  }

  /// Name of the first GPU that is supported by the Vulkan backend, or an empty string
  static std::string vulkan_device() {
    for (size_t i = 0; i < ggml_backend_dev_count(); ++i) {
      const std::string name = ggml_backend_dev_name(ggml_backend_dev_get(i));
      if (name.rfind("Vulkan", 0) == 0) {
        return name;
      }
    }
    return "";
  }

  std::filesystem::path directory_;
  std::string path_;
};

void no_problems(EngineProblem, const std::string& message) { ADD_FAILURE() << message; }

/// Image with random colors
cv::Mat noise(int width, int height, int channels, int seed = 7) {
  cv::Mat image(height, width, CV_8UC(channels));
  cv::RNG random(seed);
  random.fill(image, cv::RNG::UNIFORM, 0, 256);
  return image;
}

ImageMemory memory_of(const std::shared_ptr<cv::Mat>& image) {
  return {image, image->data, image->step * static_cast<size_t>(image->rows)};
}

void expect_near(const float* actual, const float* expected, int count, float tolerance, const char* name) {
  float largest = 0.0f;
  for (int i = 0; i < count; ++i) {
    ASSERT_TRUE(std::isfinite(actual[i])) << name << " " << i;
    largest = std::max(largest, std::abs(actual[i] - expected[i]));
  }
  EXPECT_LT(largest, tolerance) << name;
}

/// Expects that there is a query with the same box and scores in the reference for every query of the engine
void expect_same_queries(const RfdetrModel& model, const RfdetrEngine& actual, const RfdetrEngine& expected,
                         float tolerance) {
  const int classes = model.class_count();
  std::vector<bool> used(model.queries, false);
  for (int i = 0; i < model.queries; ++i) {
    float smallest = INFINITY;
    int match = 0;
    for (int j = 0; j < model.queries; ++j) {
      float distance = 0.0f;
      for (int k = 0; k < 4; ++k) {
        distance = std::max(distance, std::abs(actual.boxes()[i * 4 + k] - expected.boxes()[j * 4 + k]));
      }
      for (int k = 0; k < classes; ++k) {
        distance = std::max(distance, std::abs(actual.scores()[i * classes + k] - expected.scores()[j * classes + k]));
      }
      if (!used[j] && distance < smallest) {
        smallest = distance;
        match = j;
      }
    }
    used[match] = true;
    ASSERT_LT(smallest, tolerance) << "query " << i;
  }
}

}  // namespace

// ===========================================================================
// Model file
// ===========================================================================

TEST_F(RfdetrEngineTest, LoadsMetadata) {
  const RfdetrModel model(write_model());
  EXPECT_EQ(model.classes.front(), "ball");
  EXPECT_EQ(model.class_count(), ModelWriter::kClasses);
  EXPECT_EQ(model.queries, ModelWriter::kQueries);
  EXPECT_EQ(model.tokens(), ModelWriter::kPositions + 4);
  EXPECT_TRUE(model.is_global(1));
  EXPECT_FALSE(model.is_global(0));
  // Second token of the last window: class token, first patch
  EXPECT_EQ(model.token_row(6, 6), 3 * model.tokens_per_window() + 1);
}

TEST_F(RfdetrEngineTest, RejectsMissingAndInvalidFiles) {
  EXPECT_THROW(RfdetrModel{path_}, std::runtime_error);
  std::ofstream(path_) << "This is not a model";
  EXPECT_THROW(RfdetrModel{path_}, std::runtime_error);
}

TEST_F(RfdetrEngineTest, RejectsOtherFormatVersion) {
  ModelWriter writer;
  writer.write(path_);
  gguf_set_val_u32(writer.file(), "rfdetr.format_version", 1000);
  ASSERT_TRUE(gguf_write_to_file(writer.file(), path_.c_str(), false));
  EXPECT_THROW(RfdetrModel{path_}, std::runtime_error);
}

TEST_F(RfdetrEngineTest, RejectsMissingMetadata) {
  ModelWriter writer;
  writer.write(path_);
  gguf_remove_key(writer.file(), "rfdetr.decoder.cross_points");
  ASSERT_TRUE(gguf_write_to_file(writer.file(), path_.c_str(), false));
  EXPECT_THROW(RfdetrModel{path_}, std::runtime_error);
}

TEST_F(RfdetrEngineTest, ReportsMissingTensorsAndWrongShapes) {
  const RfdetrModel model(write_model());
  EXPECT_NO_THROW(model.tensor("enc.norm.weight", {ModelWriter::kDim}));
  EXPECT_THROW(model.tensor("enc.norm.weight", {ModelWriter::kDim + 1}), std::runtime_error);
  EXPECT_THROW(model.tensor("does.not.exist"), std::runtime_error);
}

TEST_F(RfdetrEngineTest, RejectsEveryTensorWithWrongTypeOrShape) {
  std::vector<std::pair<std::string, size_t>> tensors;  // Name and number of dimensions
  ModelWriter unchanged;
  unchanged.modify = [&](const std::string& name, ggml_type, const std::vector<int64_t>& shape) {
    tensors.emplace_back(name, shape.size());
  };
  unchanged.write(path_);
  ASSERT_NO_THROW(RfdetrModel{path_});
  ASSERT_FALSE(tensors.empty());

  for (const auto& [changed, dimensions] : tensors) {
    for (size_t change = 0; change <= dimensions; ++change) {  // The last one is the type
      ModelWriter writer;
      writer.modify = [&, &changed = changed, &dimensions = dimensions](const std::string& name, ggml_type& type,
                                                                        std::vector<int64_t>& shape) {
        if (name == changed && change < dimensions) {
          shape[change] += 1;
        } else if (name == changed) {
          type = type == GGML_TYPE_F16 ? GGML_TYPE_F32 : GGML_TYPE_F16;
        }
      };
      writer.write(path_);
      EXPECT_THROW(RfdetrModel{path_}, std::runtime_error) << changed << ", change " << change;
    }
  }
}

TEST_F(RfdetrEngineTest, RejectsWrongNumberOfClasses) {
  std::vector<const char*> names = {"ball", "goalpost", "obstacle", "robot", "unknown", "another"};
  for (const size_t count : {names.size() - 2, names.size()}) {
    ModelWriter writer;
    writer.write(path_);
    gguf_set_arr_str(writer.file(), "rfdetr.classes", names.data(), count);
    ASSERT_TRUE(gguf_write_to_file(writer.file(), path_.c_str(), false));
    EXPECT_THROW(RfdetrModel{path_}, std::runtime_error) << count << " classes";
  }
}

TEST_F(RfdetrEngineTest, RejectsInvalidLayers) {
  for (const char* key : {"rfdetr.encoder.global_layers", "rfdetr.encoder.feature_layers"}) {
    for (const std::vector<int32_t>& layers : {std::vector<int32_t>{-1, 2}, {0, 3}, {2, 0}, {1, 1}}) {
      ModelWriter writer;
      writer.write(path_);
      gguf_set_arr_data(writer.file(), key, GGUF_TYPE_INT32, layers.data(), layers.size());
      ASSERT_TRUE(gguf_write_to_file(writer.file(), path_.c_str(), false));
      EXPECT_THROW(RfdetrModel{path_}, std::runtime_error) << key << " " << layers[0] << " " << layers[1];
    }
  }
}

// ===========================================================================
// Engines
// ===========================================================================

TEST_F(RfdetrEngineTest, UnknownDeviceIsAnError) {
  const RfdetrModel model(write_model());
  EXPECT_THROW(create_engine(model, "NotADevice", no_problems), std::runtime_error);
}

TEST_F(RfdetrEngineTest, CpuResultsAreFiniteAndDependOnTheInput) {
  const RfdetrModel model(write_model());
  const auto engine = create_engine(model, "CPU", no_problems);
  const int pixels = model.mask_size() * model.mask_size();
  EXPECT_THROW(engine->run(), std::logic_error) << "There is no image yet";
  engine->set_image({cv::Mat(50, 50, CV_8UC3, cv::Scalar::all(0)), PixelFormat::kBgr8});
  engine->run();
  const std::vector<float> empty_mask(engine->mask(), engine->mask() + pixels);
  engine->set_image({noise(300, 200, 3), PixelFormat::kBgr8});
  engine->run();
  float largest = 0.0f;
  for (int i = 0; i < pixels; ++i) {
    ASSERT_TRUE(std::isfinite(engine->mask()[i]));
    largest = std::max(largest, std::abs(engine->mask()[i] - empty_mask[i]));
  }
  EXPECT_GT(largest, 0.1f);
}

/// Compares every variant of the kernels with the generic operations on the CPU
class VulkanVariantTest : public RfdetrEngineTest, public ::testing::WithParamInterface<const char*> {
 protected:
  void SetUp() override {
    const std::string name = std::string("rfdetr_vulkan_") + GetParam();
    directory_ = std::filesystem::path(::testing::TempDir()) / name;
    std::filesystem::create_directories(directory_ / "gguf");
    path_ = (directory_ / "gguf" / "rfdetr.gguf").string();
    setenv("BITBOTS_VISION_KERNELS", GetParam(), 1);
  }
  void TearDown() override {
    unsetenv("BITBOTS_VISION_KERNELS");
    RfdetrEngineTest::TearDown();
  }

  /// Skips the test if the variant supports neither this device nor the dimensions of the model
  void compare_with_cpu(const RfdetrModel& model) {
    const std::string device = vulkan_device();
    if (device.empty()) {
      GTEST_SKIP() << "This machine has no Vulkan device";
    }
    std::unique_ptr<RfdetrEngine> engine;
    try {
      engine = create_engine(model, device, no_problems);
    } catch (const std::runtime_error& e) {
      const std::string problem = e.what();
      const bool too_small = model.queries < ModelWriter::kQueries && problem.find("too few rows") != std::string::npos;
      if (!too_small && problem.find("BITBOTS_VISION_KERNELS") == std::string::npos) {
        throw;
      }
      GTEST_SKIP() << problem;
    }
    const auto reference = create_engine(model, "CPU", no_problems);
    const cv::Mat image = noise(300, 200, 3);
    engine->set_image({image, PixelFormat::kBgr8});
    reference->set_image({image, PixelFormat::kBgr8});
    reference->run();
    for (int run = 0; run < 2; ++run) {  // The recorded commands have to be reusable
      engine->run();
      expect_near(engine->mask(), reference->mask(), model.mask_size() * model.mask_size(), 0.03f, "mask");
      expect_same_queries(model, *engine, *reference, 0.03f);
    }
  }
};

TEST_P(VulkanVariantTest, MatchesCpu) { compare_with_cpu(RfdetrModel(write_model())); }

TEST_P(VulkanVariantTest, FewQueriesMatchCpuOrAreRejected) {
  ModelWriter(33).write(path_);  // Not a multiple of any block size, and too few for the larger blocks
  compare_with_cpu(RfdetrModel(path_));
}

TEST_F(RfdetrEngineTest, VulkanRejectsUnsupportedDimensions) {
  const std::string device = vulkan_device();
  if (device.empty()) {
    GTEST_SKIP() << "This machine has no Vulkan device";
  }
  ModelWriter(17).write(path_);  // Less queries than the smallest block of any variant
  const RfdetrModel model(path_);
  EXPECT_THROW(create_engine(model, device, no_problems), std::runtime_error);
}

TEST_F(RfdetrEngineTest, UsesTheCpuIfTheGpuFails) {
  if (vulkan_device().empty()) {
    GTEST_SKIP() << "This machine has no Vulkan device";
  }
  ModelWriter(17).write(path_);  // Causes an error on all GPUs, see above
  std::vector<EngineProblem> problems;
  const auto engine = create_engine(RfdetrModel(path_), "",
                                    [&](EngineProblem problem, const std::string&) { problems.push_back(problem); });
  ASSERT_GE(problems.size(), 2u);
  EXPECT_EQ(problems.front(), EngineProblem::kDeviceFailed);
  EXPECT_EQ(problems.back(), EngineProblem::kSlow);
  engine->set_image({noise(300, 200, 3), PixelFormat::kBgr8});
  EXPECT_NO_THROW(engine->run());
}

/// Compares the conversion of images on the GPU with the one on the CPU
class VulkanImageTest : public RfdetrEngineTest {
 protected:
  void SetUp() override {
    RfdetrEngineTest::SetUp();
    const std::string device = vulkan_device();
    if (device.empty()) {
      GTEST_SKIP() << "This machine has no Vulkan device";
    }
    model_ = std::make_unique<RfdetrModel>(write_model());
    engine_ = create_engine(*model_, device, no_problems);
    reference_ = create_engine(*model_, "CPU", no_problems);
  }

  std::vector<float> run(RfdetrEngine& engine, const ImageView& image, const ImageMemory& memory = {}) {
    engine.set_image(image, memory);
    engine.run();
    return {engine.mask(), engine.mask() + model_->mask_size() * model_->mask_size()};
  }

  void expect_same_as_cpu(const ImageView& image, const ImageMemory& memory = {}) {
    const auto actual = run(*engine_, image, memory);
    const auto expected = run(*reference_, image);
    expect_near(actual.data(), expected.data(), static_cast<int>(actual.size()), 0.03f, "mask");
  }

  std::unique_ptr<RfdetrModel> model_;
  std::unique_ptr<RfdetrEngine> engine_;
  std::unique_ptr<RfdetrEngine> reference_;
};

TEST_F(VulkanImageTest, SupportsAllFormatsAndSizes) {
  for (const auto format : {PixelFormat::kBgr8, PixelFormat::kRgb8, PixelFormat::kBgra8, PixelFormat::kRgba8}) {
    const int channels = format == PixelFormat::kBgr8 || format == PixelFormat::kRgb8 ? 3 : 4;
    SCOPED_TRACE(static_cast<int>(format));
    // Smaller, equal, exactly twice as large, and larger than the network input
    for (const cv::Size size : {cv::Size(77, 101), cv::Size(192, 192), cv::Size(384, 384), cv::Size(1280, 721)}) {
      SCOPED_TRACE(size.width);
      expect_same_as_cpu({noise(size.width, size.height, channels), format});
    }
  }
}

TEST_F(VulkanImageTest, ChannelOrderMatters) {
  cv::Mat image(100, 100, CV_8UC3, cv::Scalar(250, 100, 10));
  const auto bgr = run(*engine_, {image, PixelFormat::kBgr8});
  EXPECT_NE(bgr, run(*engine_, {image, PixelFormat::kRgb8}));
  cv::Mat swapped(100, 100, CV_8UC4, cv::Scalar(10, 100, 250, 77));
  EXPECT_EQ(bgr, run(*engine_, {swapped, PixelFormat::kRgba8}));
}

TEST_F(VulkanImageTest, IgnoresPaddingOfLines) {
  const cv::Mat image = noise(301, 200, 3);
  expect_same_as_cpu({image(cv::Rect(5, 7, 211, 150)), PixelFormat::kBgr8});
}

TEST_F(VulkanImageTest, ReadsSharedMemoryInEveryRun) {
  for (const auto format : {PixelFormat::kBgr8, PixelFormat::kRgb8, PixelFormat::kBgra8, PixelFormat::kRgba8}) {
    SCOPED_TRACE(static_cast<int>(format));
    const int channels = format == PixelFormat::kBgr8 || format == PixelFormat::kRgb8 ? 3 : 4;
    const auto image = std::make_shared<cv::Mat>(noise(641, 480, channels));
    for (int seed = 0; seed < 3; ++seed) {
      noise(641, 480, channels, seed).copyTo(*image);  // Keeps the memory
      SCOPED_TRACE(seed);
      expect_same_as_cpu({*image, format}, memory_of(image));
    }
  }
  if (!engine_->uses_image_memory()) {
    GTEST_SKIP() << "The device can't access host memory, so only copies were tested";
  }
}

TEST_F(VulkanImageTest, SwitchesBetweenMemory) {
  const auto small = std::make_shared<cv::Mat>(noise(320, 240, 3, 1));
  const auto large = std::make_shared<cv::Mat>(noise(1280, 720, 3, 2));
  for (int i = 0; i < 2; ++i) {
    expect_same_as_cpu({*small, PixelFormat::kBgr8}, memory_of(small));
    expect_same_as_cpu({*large, PixelFormat::kBgr8}, memory_of(large));
    expect_same_as_cpu({*small, PixelFormat::kBgr8});  // Copied
    EXPECT_FALSE(engine_->uses_image_memory());
    expect_same_as_cpu({*large, PixelFormat::kBgr8});  // Needs more memory than the previous copy
  }
}

TEST_F(VulkanImageTest, RejectsInvalidImages) {
  const auto image = std::make_shared<cv::Mat>(noise(64, 64, 3));
  EXPECT_THROW(engine_->run(), std::logic_error);
  EXPECT_THROW(engine_->set_image({}), std::invalid_argument);
  const cv::Mat other = noise(64, 64, 3);
  EXPECT_THROW(engine_->set_image({other, PixelFormat::kBgr8}, memory_of(image)), std::invalid_argument);
  EXPECT_THROW(engine_->run(), std::logic_error) << "The previous image must not be used instead";
}

INSTANTIATE_TEST_SUITE_P(Kernels, VulkanVariantTest, ::testing::Values("fp32", "fp16", "khr", "nv", "cm2"),
                         [](const auto& info) { return std::string(info.param); });

// ===========================================================================
// Handler
// ===========================================================================

TEST_F(RfdetrEngineTest, HandlerProvidesResultsInImageResolution) {
  write_model();
  setenv("BITBOTS_VISION_DEVICE", "CPU", 1);
  RfdetrConfig config;
  config.default_conf_threshold = 0.0f;
  // The path of the directory has to be sufficient
  RfdetrHandler handler(directory_.string(), config, rclcpp::get_logger("test"));
  unsetenv("BITBOTS_VISION_DEVICE");
  EXPECT_FALSE(handler.predict()) << "There is no image yet";
  handler.set_image({cv::Mat(120, 200, CV_8UC3, cv::Scalar(30, 90, 60)), PixelFormat::kBgr8});
  ASSERT_TRUE(handler.predict());
  size_t candidates = 0;
  for (const std::string& name : handler.detection_class_names()) {
    candidates += handler.get_detection_candidates_for(name).size();
  }
  EXPECT_EQ(candidates, static_cast<size_t>(ModelWriter::kQueries));
  EXPECT_EQ(handler.get_line_mask().size(), cv::Size(200, 120));
  EXPECT_TRUE(handler.get_detection_candidates_for("no such class").empty());
}
