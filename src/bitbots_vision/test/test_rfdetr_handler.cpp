#include <gtest/gtest.h>
#include <onnxruntime/core/session/onnxruntime_cxx_api.h>

#include <algorithm>
#include <bitbots_vision/rfdetr_handler.hpp>
#include <filesystem>
#include <fstream>
#include <optional>
#include <rclcpp/logger.hpp>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// Execution provider availability tests
// ---------------------------------------------------------------------------

// These tests verify that the ONNX Runtime built-in provider list API works
// correctly and that our priority-based registration logic is sound — without
// actually loading a model.

TEST(GetAvailableProviders, ReturnsList) {
  const auto providers = Ort::GetAvailableProviders();
  EXPECT_FALSE(providers.empty()) << "ONNX Runtime must always have at least CPUExecutionProvider";
}

TEST(GetAvailableProviders, AlwaysHasCPU) {
  const auto providers = Ort::GetAvailableProviders();
  bool has_cpu = std::find(providers.begin(), providers.end(), "CPUExecutionProvider") != providers.end();
  EXPECT_TRUE(has_cpu) << "CPUExecutionProvider must always be available";
}

TEST(GetAvailableProviders, KnownProviderNames) {
  // Providers must use the canonical ORT names, not shortened versions.
  // This test documents the expected names so any future rename is caught early.
  const auto providers = Ort::GetAvailableProviders();

  // Every name in the list must be non-empty
  for (const auto& ep : providers) {
    EXPECT_FALSE(ep.empty());
  }

  // If CUDA is present it must use the canonical full name
  bool has_cuda = std::find(providers.begin(), providers.end(), "CUDAExecutionProvider") != providers.end();
  bool has_cuda_short = std::find(providers.begin(), providers.end(), "CUDA") != providers.end();
  EXPECT_FALSE(has_cuda_short) << "ORT should report 'CUDAExecutionProvider', not 'CUDA'";
  (void)has_cuda;  // presence is optional — just validate the name if present
}

// ---------------------------------------------------------------------------
// Provider priority selection helper (mirrors rfdetr_handler.cpp logic)
// ---------------------------------------------------------------------------

static std::vector<std::string> select_providers(const std::vector<std::string>& available,
                                                 const std::vector<std::string>& priority) {
  std::vector<std::string> selected;
  for (const auto& ep : priority) {
    if (std::find(available.begin(), available.end(), ep) != available.end()) {
      selected.push_back(ep);
    }
  }
  return selected;
}

TEST(ProviderPrioritySelection, OrderPreserved) {
  const std::vector<std::string> available = {"CUDAExecutionProvider", "CPUExecutionProvider",
                                              "TensorrtExecutionProvider"};
  const std::vector<std::string> priority = {"TensorrtExecutionProvider", "CUDAExecutionProvider",
                                             "CPUExecutionProvider"};

  auto selected = select_providers(available, priority);

  ASSERT_EQ(selected.size(), 3u);
  EXPECT_EQ(selected[0], "TensorrtExecutionProvider");
  EXPECT_EQ(selected[1], "CUDAExecutionProvider");
  EXPECT_EQ(selected[2], "CPUExecutionProvider");
}

TEST(ProviderPrioritySelection, UnavailableProviderSkipped) {
  const std::vector<std::string> available = {"CPUExecutionProvider"};
  const std::vector<std::string> priority = {"TensorrtExecutionProvider", "CUDAExecutionProvider",
                                             "CPUExecutionProvider"};

  auto selected = select_providers(available, priority);

  ASSERT_EQ(selected.size(), 1u);
  EXPECT_EQ(selected[0], "CPUExecutionProvider");
}

TEST(ProviderPrioritySelection, AllAvailable) {
  const std::vector<std::string> available = {
      "TensorrtExecutionProvider",
      "CUDAExecutionProvider",
      "WebGPUExecutionProvider",
      "CPUExecutionProvider",
  };
  const std::vector<std::string> priority = {
      "TensorrtExecutionProvider",
      "CUDAExecutionProvider",
      "WebGPUExecutionProvider",
      "CPUExecutionProvider",
  };

  auto selected = select_providers(available, priority);

  EXPECT_EQ(selected, priority);
}

TEST(ProviderPrioritySelection, NoneAvailableFromPriority) {
  // ORT build has only CPU, but priority asks for GPU providers that don't exist here
  const std::vector<std::string> available = {"CPUExecutionProvider"};
  const std::vector<std::string> priority = {"TensorrtExecutionProvider", "CUDAExecutionProvider"};

  auto selected = select_providers(available, priority);
  EXPECT_TRUE(selected.empty());
}

TEST(ProviderPrioritySelection, RealOrtBuildAlwaysSelectsCPU) {
  // Integration check: running against the actual ORT build
  const auto available = Ort::GetAvailableProviders();
  const std::vector<std::string> priority = {
      "TensorrtExecutionProvider",
      "CUDAExecutionProvider",
      "WebGPUExecutionProvider",
      "CPUExecutionProvider",
  };

  auto selected = select_providers(available, priority);

  EXPECT_FALSE(selected.empty()) << "At least CPUExecutionProvider should be selected";
  EXPECT_EQ(selected.back(), "CPUExecutionProvider");
}

// ---------------------------------------------------------------------------
// Float32 retry: failures must not throw, so the CPU fallback stays reachable
// ---------------------------------------------------------------------------

class LoadModelAsFloat32 : public ::testing::Test {
 protected:
  void SetUp() override {
    const auto* test = ::testing::UnitTest::GetInstance()->current_test_info();
    path_ = std::filesystem::path(::testing::TempDir()) / (std::string("bitbots_vision_") + test->name() + ".onnx");
    std::filesystem::remove(path_);
  }
  void TearDown() override { std::filesystem::remove(path_); }

  std::optional<std::string> load(const std::string& content) {
    std::ofstream(path_, std::ios::binary) << content;
    return load();
  }
  std::optional<std::string> load() {
    return bitbots_vision::load_model_as_float32(path_.string(), rclcpp::get_logger("test_rfdetr_handler"));
  }

  std::filesystem::path path_;
};

TEST_F(LoadModelAsFloat32, MissingFileIsReported) { EXPECT_EQ(load(), std::nullopt); }

TEST_F(LoadModelAsFloat32, EmptyFileIsReported) { EXPECT_EQ(load(""), std::nullopt); }

TEST_F(LoadModelAsFloat32, MalformedModelIsReported) {
  EXPECT_EQ(load(std::string("\x3a\xff\xff\xff\x0f", 5)), std::nullopt);
}

TEST_F(LoadModelAsFloat32, ModelWithoutFloat16IsNotRetried) {
  // ModelProto with a graph (field 7) that only has a name (field 2)
  EXPECT_EQ(load(std::string("\x3a\x03\x12\x01g", 5)), std::nullopt);
}

TEST_F(LoadModelAsFloat32, Float16ModelIsConverted) {
  // ModelProto > graph (7) > initializer (5) with data_type (2) FLOAT16 and two bytes of raw_data (9)
  const std::string model("\x3a\x08\x2a\x06\x10\x0a\x4a\x02\x00\x3c", 10);
  const auto converted = load(model);
  ASSERT_TRUE(converted.has_value());
  EXPECT_NE(*converted, model);
}
