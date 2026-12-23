#include <gtest/gtest.h>

#include <bitbots_vision/model_config.hpp>
#include <bitbots_vision/rfdetr_handler.hpp>
#include <bitbots_vision/sanity_check.hpp>
#include <cstdlib>
#include <filesystem>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logging.hpp>
#include <string>
#include <unordered_map>
#include <vector>

using namespace bitbots_vision;

namespace {

class MockHandler : public RfdetrHandlerInterface {
 public:
  MockHandler(std::unordered_map<std::string, std::vector<Candidate>> dets, cv::Mat mask, bool cpu_only = false)
      : dets_(std::move(dets)), mask_(std::move(mask)), cpu_only_(cpu_only) {}

  void reconfigure(const RfdetrConfig& cfg) override { last_cfg = cfg; }
  void set_image(const cv::Mat& bgr_image) override { last_image_size = bgr_image.size(); }
  void predict() override { predict_calls++; }
  std::vector<Candidate> get_detection_candidates_for(const std::string& class_name) override {
    auto it = dets_.find(class_name);
    return (it != dets_.end()) ? it->second : std::vector<Candidate>{};
  }
  cv::Mat get_line_mask() override { return mask_.clone(); }
  const std::vector<std::string>& detection_class_names() const override { return class_names_; }
  bool is_cpu_only() const override { return cpu_only_; }

  RfdetrConfig last_cfg;
  cv::Size last_image_size;
  int predict_calls{0};

 private:
  std::unordered_map<std::string, std::vector<Candidate>> dets_;
  cv::Mat mask_;
  bool cpu_only_{false};
  std::vector<std::string> class_names_{"ball", "robot", "goalpost"};
};

SanityCheckGroundTruth make_synthetic_gt() {
  SanityCheckGroundTruth gt;
  gt.bgr_image = cv::Mat(100, 200, CV_8UC3, cv::Scalar(20, 140, 20));
  gt.line_mask = cv::Mat::zeros(100, 200, CV_8UC1);
  cv::line(gt.line_mask, cv::Point(10, 50), cv::Point(190, 50), cv::Scalar(255), 4);
  gt.detections["ball"] = {Candidate::from_x1y1x2y2(40, 40, 60, 60, 1.0f)};
  gt.detections["robot"] = {Candidate::from_x1y1x2y2(100, 20, 140, 80, 1.0f)};
  return gt;
}

std::filesystem::path find_installed_model_dir() {
  const char* prefix = std::getenv("CONDA_PREFIX");
  if (!prefix) {
    prefix = std::getenv("PIXI_PREFIX");
  }
  if (!prefix) {
    return {};
  }
  const std::filesystem::path share_dir = std::filesystem::path(prefix) / "share";
  if (!std::filesystem::exists(share_dir)) {
    return {};
  }
  for (const auto& entry : std::filesystem::directory_iterator(share_dir)) {
    if (entry.is_directory() && entry.path().filename().string().rfind("bitbots_model_", 0) == 0 &&
        std::filesystem::exists(entry.path() / "onnx" / "rfdetr.onnx")) {
      return entry.path();
    }
  }
  return {};
}

}  // namespace

TEST(SanityCheckMetrics, BoxIoUAndMasks) {
  const Candidate a = Candidate::from_x1y1x2y2(0, 0, 10, 10, 0.9f);
  const Candidate b = Candidate::from_x1y1x2y2(5, 0, 15, 10, 0.9f);
  const Candidate c = Candidate::from_x1y1x2y2(20, 20, 30, 30, 0.9f);
  EXPECT_FLOAT_EQ(box_iou(a, a), 1.0f);
  EXPECT_NEAR(box_iou(a, b), 50.0f / 150.0f, 1e-5f);
  EXPECT_FLOAT_EQ(box_iou(a, c), 0.0f);

  cv::Mat m1 = cv::Mat::zeros(10, 10, CV_8UC1);
  cv::Mat m2 = cv::Mat::zeros(10, 10, CV_8UC1);
  m1(cv::Rect(0, 0, 4, 4)) = 255;
  m2(cv::Rect(2, 0, 4, 4)) = 255;
  EXPECT_FLOAT_EQ(mask_dice(m1, m1), 1.0f);
  EXPECT_FLOAT_EQ(mask_iou(m1, m1), 1.0f);
  EXPECT_NEAR(mask_dice(m1, m2), 16.0f / 32.0f, 1e-5f);
  EXPECT_NEAR(mask_iou(m1, m2), 8.0f / 24.0f, 1e-5f);
}

TEST(SanityCheckEvaluate, PassesOnHealthyApproximateGtAndTightCpuMatch) {
  const auto gt = make_synthetic_gt();
  // Active predictions slightly shifted from GT (simulating a future model),
  // and within 1 px / tiny rating diff of the CPU reference.
  cv::Mat cpu_mask = gt.line_mask.clone();
  cv::Mat gpu_mask = gt.line_mask.clone();
  gpu_mask.at<uint8_t>(50, 10) = 0;  // 1 flipped pixel

  MockHandler cpu({{"ball", {Candidate::from_x1y1x2y2(41, 40, 61, 60, 0.995f)}},
                   {"robot", {Candidate::from_x1y1x2y2(101, 20, 141, 79, 0.992f)}}},
                  cpu_mask, true);
  MockHandler gpu({{"ball", {Candidate::from_x1y1x2y2(41, 40, 61, 60, 0.9949f)}},
                   {"robot", {Candidate::from_x1y1x2y2(101, 20, 140, 79, 0.9921f)}}},
                  gpu_mask, false);

  RfdetrConfig restore_cfg;
  restore_cfg.default_conf_threshold = 0.42f;

  const auto report = run_startup_sanity_check(gpu, &cpu, gt, restore_cfg);
  EXPECT_TRUE(report.ok) << report.summary();
  EXPECT_TRUE(report.ground_truth_ok);
  EXPECT_TRUE(report.cpu_equivalence_checked);
  EXPECT_TRUE(report.cpu_equivalence_ok);
  EXPECT_FALSE(report.cpu_bit_exact);
  EXPECT_EQ(report.max_cpu_box_px_diff, 1);
  EXPECT_EQ(report.cpu_line_mask_diff_px, 1);
  // Verify runtime config was restored on both handlers.
  EXPECT_FLOAT_EQ(gpu.last_cfg.default_conf_threshold, 0.42f);
  EXPECT_FLOAT_EQ(cpu.last_cfg.default_conf_threshold, 0.42f);
}

TEST(SanityCheckEvaluate, BitExactModeRejectsSinglePixelDiff) {
  const auto gt = make_synthetic_gt();
  cv::Mat gpu_mask = gt.line_mask.clone();
  gpu_mask.at<uint8_t>(50, 10) = 0;

  MockHandler cpu(gt.detections, gt.line_mask, true);
  MockHandler gpu(gt.detections, gpu_mask, false);

  SanityCheckConfig cfg;
  cfg.require_bit_exact_cpu_match = true;

  const auto report = run_startup_sanity_check(gpu, &cpu, gt, RfdetrConfig{}, cfg);
  EXPECT_FALSE(report.ok);
  EXPECT_TRUE(report.ground_truth_ok);
  EXPECT_FALSE(report.cpu_equivalence_ok);
  EXPECT_FALSE(report.cpu_bit_exact);
}

TEST(SanityCheckEvaluate, BitExactModePassesWhenIdentical) {
  const auto gt = make_synthetic_gt();
  MockHandler cpu(gt.detections, gt.line_mask, true);
  MockHandler gpu(gt.detections, gt.line_mask, false);

  SanityCheckConfig cfg;
  cfg.require_bit_exact_cpu_match = true;

  const auto report = run_startup_sanity_check(gpu, &cpu, gt, RfdetrConfig{}, cfg);
  EXPECT_TRUE(report.ok) << report.summary();
  EXPECT_TRUE(report.cpu_bit_exact);
}

TEST(SanityCheckEvaluate, FailsWhenBallMissingOrMaskEmpty) {
  const auto gt = make_synthetic_gt();
  MockHandler cpu(gt.detections, gt.line_mask, true);
  // Simulates corrupted GPU session: ball gone and line mask empty.
  MockHandler broken_gpu({{"ball", {}}, {"robot", gt.detections.at("robot")}},
                         cv::Mat::zeros(gt.line_mask.size(), CV_8UC1), false);

  const auto report = run_startup_sanity_check(broken_gpu, &cpu, gt, RfdetrConfig{});
  EXPECT_FALSE(report.ok);
  EXPECT_FALSE(report.ground_truth_ok);
  EXPECT_FALSE(report.cpu_equivalence_ok);
  EXPECT_GE(report.failures.size(), 2u);
}

TEST(SanityCheckEvaluate, FailsOnDetectionFlood) {
  const auto gt = make_synthetic_gt();
  std::vector<Candidate> flood = gt.detections.at("ball");
  for (int i = 0; i < 10; ++i) {
    flood.push_back(Candidate::from_x1y1x2y2(i * 10, 0, i * 10 + 8, 8, 0.9f));
  }
  MockHandler flood_handler({{"ball", flood}, {"robot", gt.detections.at("robot")}}, gt.line_mask, true);

  const auto report = run_startup_sanity_check(flood_handler, nullptr, gt, RfdetrConfig{});
  EXPECT_FALSE(report.ok);
  EXPECT_FALSE(report.ground_truth_ok);
}

TEST(SanityCheckFixture, LoadsBundledTorso21Fixture) {
  const std::filesystem::path fixture_dir =
      std::filesystem::path(BITBOTS_VISION_SOURCE_DIR) / "test_data" / "sanity_check";
  const auto gt = SanityCheckGroundTruth::load_from(fixture_dir);
  EXPECT_EQ(gt.bgr_image.cols, 640);
  EXPECT_EQ(gt.bgr_image.rows, 360);
  EXPECT_EQ(gt.line_mask.size(), gt.bgr_image.size());
  EXPECT_GT(cv::countNonZero(gt.line_mask), 1000);
  ASSERT_EQ(gt.detections.at("ball").size(), 1u);
  ASSERT_EQ(gt.detections.at("robot").size(), 2u);
  ASSERT_EQ(gt.detections.at("goalpost").size(), 2u);
}

TEST(SanityCheckIntegration, BundledFixturePassesOnInstalledModel) {
  const auto model_dir = find_installed_model_dir();
  if (model_dir.empty()) {
    GTEST_SKIP() << "No bitbots_model_* package found under CONDA_PREFIX/PIXI_PREFIX";
  }

  const std::filesystem::path fixture_dir =
      std::filesystem::path(BITBOTS_VISION_SOURCE_DIR) / "test_data" / "sanity_check";
  const auto gt = SanityCheckGroundTruth::load_from(fixture_dir);
  const auto model_config = ModelConfig::load_from(model_dir.string());
  auto logger = rclcpp::get_logger("test_sanity_check");

  SanityCheckConfig sc_cfg;
  RfdetrHandler active(model_dir.string(), model_config, sc_cfg.inference_config, logger, /*force_cpu=*/false);

  std::unique_ptr<RfdetrHandler> cpu_ref;
  if (!active.is_cpu_only()) {
    cpu_ref = std::make_unique<RfdetrHandler>(model_dir.string(), model_config, sc_cfg.inference_config, logger,
                                              /*force_cpu=*/true);
  }

  const auto report = run_startup_sanity_check(active, cpu_ref.get(), gt, sc_cfg.inference_config, sc_cfg);
  EXPECT_TRUE(report.ok) << report.summary()
                         << (report.failures.empty() ? "" : (" | first failure: " + report.failures.front()));
}
