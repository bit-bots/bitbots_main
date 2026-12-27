#include <gtest/gtest.h>

#include <bitbots_vision/candidate.hpp>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <cmath>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <unordered_map>
#include <vector>

using namespace bitbots_vision::processing;
using bitbots_vision::Candidate;
using bitbots_vision::PixelFormat;

// ===========================================================================
// PatchPreprocessor
// ===========================================================================

namespace {

constexpr float kMean[3] = {0.485f, 0.456f, 0.406f};
constexpr float kStd[3] = {0.229f, 0.224f, 0.225f};
constexpr uint16_t kUntouched = 0x1234;

/// Runs the preprocessing and returns the rows [tokens][values] as full precision floats
std::vector<float> preprocess(const cv::Mat& image, int image_size, int patch_size, int windows,
                              PixelFormat format = PixelFormat::kBgr8) {
  const int patches = image_size / patch_size;
  const int rows = patches * patches + windows * windows;
  cv::Mat half(rows, patch_size * patch_size * 3, CV_16U, cv::Scalar(kUntouched));
  PatchPreprocessor(image_size, patch_size, windows).write_patches({image, format}, half.ptr<uint16_t>());
  cv::Mat full;
  cv::Mat(rows, half.cols, CV_16F, half.data).convertTo(full, CV_32F);
  return {full.begin<float>(), full.end<float>()};
}

}  // namespace

TEST(ResizeBilinear, IsAccurateOnAllPlatforms) {
  cv::RNG random(3);
  for (const int channels : {3, 4}) {
    // Smaller, equal, exactly twice as large, and larger than the result
    for (const cv::Size size :
         {cv::Size(1, 1), cv::Size(20, 31), cv::Size(64, 64), cv::Size(128, 128), cv::Size(301, 200)}) {
      cv::Mat image(size, CV_8UC(channels));
      random.fill(image, cv::RNG::UNIFORM, 0, 256);
      cv::Mat result;
      resize_bilinear({image, channels == 3 ? PixelFormat::kBgr8 : PixelFormat::kBgra8}, 64, result);
      cv::Mat expected;
      image.convertTo(expected, CV_64F);
      cv::resize(expected, expected, cv::Size(64, 64));
      result.convertTo(result, CV_64F);
      EXPECT_LT(cv::norm(result, expected, cv::NORM_INF), 1.0) << size << " " << channels;
    }
  }
}

TEST(PatchPreprocessor, NormalizesAndConvertsToRgb) {
  // The resize ignores the aspect ratio, so there must not be a border
  const cv::Mat bgr(100, 200, CV_8UC3, cv::Scalar(0, 128, 255));
  const auto values = preprocess(bgr, 32, 16, 1);
  const int row = 16 * 16 * 3;
  ASSERT_EQ(values.size(), static_cast<size_t>(5 * row));
  const float rgb[3] = {1.0f, 128.0f / 255.0f, 0.0f};
  for (size_t i = row; i < values.size(); ++i) {
    ASSERT_NEAR(values[i], (rgb[i % 3] - kMean[i % 3]) / kStd[i % 3], 2e-3f);
  }
}

TEST(PatchPreprocessor, SupportsAllFormats) {
  const auto expected = preprocess(cv::Mat(100, 200, CV_8UC3, cv::Scalar(20, 128, 255)), 32, 16, 1);
  EXPECT_EQ(expected, preprocess(cv::Mat(100, 200, CV_8UC3, cv::Scalar(255, 128, 20)), 32, 16, 1, PixelFormat::kRgb8));
  EXPECT_EQ(expected,
            preprocess(cv::Mat(100, 200, CV_8UC4, cv::Scalar(20, 128, 255, 77)), 32, 16, 1, PixelFormat::kBgra8));
  EXPECT_EQ(expected,
            preprocess(cv::Mat(100, 200, CV_8UC4, cv::Scalar(255, 128, 20, 77)), 32, 16, 1, PixelFormat::kRgba8));
}

TEST(PatchPreprocessor, OrdersPixelsByWindowPatchAndLine) {
  // 8x8 pixels, which consist of 2x2 windows of 2x2 patches of 2x2 pixels. The red channel identifies the pixel.
  cv::Mat bgr(8, 8, CV_8UC3);
  for (int y = 0; y < 8; ++y) {
    for (int x = 0; x < 8; ++x) {
      bgr.at<cv::Vec3b>(y, x) = cv::Vec3b(0, 0, static_cast<uint8_t>(y * 8 + x));
    }
  }
  const auto values = preprocess(bgr, 8, 2, 2);
  const auto pixel = [&](int window, int patch, int index) {
    const float value = values[((window * 5 + 1 + patch) * 4 + index) * 3];
    return static_cast<int>(std::lround((value * kStd[0] + kMean[0]) * 255.0f));
  };
  EXPECT_EQ(pixel(0, 0, 0), 0);
  EXPECT_EQ(pixel(0, 0, 1), 1);   // Next column
  EXPECT_EQ(pixel(0, 0, 2), 8);   // Next line
  EXPECT_EQ(pixel(0, 1, 0), 2);   // Next patch
  EXPECT_EQ(pixel(0, 2, 0), 16);  // Next row of patches
  EXPECT_EQ(pixel(1, 0, 0), 4);   // Next window
  EXPECT_EQ(pixel(2, 0, 0), 32);  // Next row of windows
  EXPECT_EQ(pixel(3, 3, 3), 63);  // Last pixel
}

TEST(PatchPreprocessor, DoesNotModifyClassTokens) {
  std::vector<uint16_t> rows(5 * 16 * 16 * 3, kUntouched);
  PatchPreprocessor(32, 16, 1).write_patches({cv::Mat(32, 32, CV_8UC3, cv::Scalar(9, 9, 9)), PixelFormat::kBgr8},
                                             rows.data());
  for (int i = 0; i < 16 * 16 * 3; ++i) {
    ASSERT_EQ(rows[i], kUntouched);
  }
  EXPECT_NE(rows[16 * 16 * 3], kUntouched);
}

// ===========================================================================
// postprocess_detections_rfdetr
// ===========================================================================

TEST(PostprocessDetectionsRfdetr, Empty_ReturnsEmptyMap) {
  auto result = postprocess_detections_rfdetr(nullptr, nullptr, 0, 4, {"ball", "unknown", "goalpost", "robot"}, {},
                                              0.5f, 416, 416);
  EXPECT_TRUE(result.empty());
}

TEST(PostprocessDetectionsRfdetr, BelowConfThreshold_Filtered) {
  // Near-uniform logits -> softmax confidence close to 1/num_classes, well below 0.5
  std::vector<float> dets = {0.5f, 0.5f, 0.1f, 0.1f};
  std::vector<float> logits = {0.1f, 0.0f, 0.0f, 0.0f};

  auto result = postprocess_detections_rfdetr(dets.data(), logits.data(), 1, 4,
                                              {"ball", "unknown", "goalpost", "robot"}, {}, 0.9f, 416, 416);
  EXPECT_TRUE(result.empty());
}

TEST(PostprocessDetectionsRfdetr, SingleDetection_CorrectClass) {
  // Class 0 ("ball") dominant logit
  std::vector<float> dets = {0.5f, 0.5f, 0.1f, 0.1f};
  std::vector<float> logits = {10.f, -10.f, -10.f, -10.f};

  auto result = postprocess_detections_rfdetr(dets.data(), logits.data(), 1, 4,
                                              {"ball", "unknown", "goalpost", "robot"}, {}, 0.5f, 416, 416);

  ASSERT_TRUE(result.count("ball") > 0);
  EXPECT_EQ(result.at("ball").size(), 1u);
  EXPECT_TRUE(result.count("robot") == 0);
}

TEST(PostprocessDetectionsRfdetr, UnknownClass_NeverSpecialCased_JustAccumulates) {
  // Class 1 ("unknown") dominant — result should contain it under its own
  // key; the calling code simply never queries "unknown".
  std::vector<float> dets = {0.5f, 0.5f, 0.1f, 0.1f};
  std::vector<float> logits = {-10.f, 10.f, -10.f, -10.f};

  auto result = postprocess_detections_rfdetr(dets.data(), logits.data(), 1, 4,
                                              {"ball", "unknown", "goalpost", "robot"}, {}, 0.5f, 416, 416);

  ASSERT_TRUE(result.count("unknown") > 0);
  EXPECT_EQ(result.at("unknown").size(), 1u);
}

TEST(PostprocessDetectionsRfdetr, CoordinateDecode_UsesOriginalImageDims) {
  // cx=0.5, cy=0.5, w=0.25, h=0.5 normalized, orig image 800x400 (w x h)
  // x1 = (0.5 - 0.125) * 800 = 300, x2 = (0.5 + 0.125) * 800 = 500
  // y1 = (0.5 - 0.25) * 400 = 100,  y2 = (0.5 + 0.25) * 400 = 300
  std::vector<float> dets = {0.5f, 0.5f, 0.25f, 0.5f};
  std::vector<float> logits = {10.f, -10.f, -10.f, -10.f};

  auto result = postprocess_detections_rfdetr(dets.data(), logits.data(), 1, 4,
                                              {"ball", "unknown", "goalpost", "robot"}, {}, 0.5f,
                                              /*orig_h=*/400, /*orig_w=*/800);

  ASSERT_TRUE(result.count("ball") > 0);
  const auto& c = result.at("ball")[0];
  EXPECT_NEAR(c.x1, 300, 1);
  EXPECT_NEAR(c.y1, 100, 1);
  EXPECT_NEAR(c.x2(), 500, 1);
  EXPECT_NEAR(c.y2(), 300, 1);
}

TEST(PostprocessDetectionsRfdetr, NoNms_OverlappingSameClassDetections_BothKept) {
  // Two nearly-identical high-confidence ball detections — RF-DETR does no
  // NMS, so both must be kept (unlike the old YOEO pipeline).
  std::vector<float> dets = {
      0.5f,  0.5f,  0.2f, 0.2f,  //
      0.51f, 0.51f, 0.2f, 0.2f,  //
  };
  std::vector<float> logits = {
      10.f, -10.f, -10.f, -10.f,  //
      9.f,  -10.f, -10.f, -10.f,  //
  };

  auto result = postprocess_detections_rfdetr(dets.data(), logits.data(), 2, 4,
                                              {"ball", "unknown", "goalpost", "robot"}, {}, 0.5f, 416, 416);

  ASSERT_TRUE(result.count("ball") > 0);
  EXPECT_EQ(result.at("ball").size(), 2u);
}

TEST(PostprocessDetectionsRfdetr, ConfidenceStoredInCandidate) {
  std::vector<float> dets = {0.5f, 0.5f, 0.2f, 0.2f};
  // logits chosen so softmax(class 0) is a known, computable value
  std::vector<float> logits = {2.0f, 0.0f, 0.0f, 0.0f};
  const float e = std::exp(1.f);  // relative to subtracting max(2.0): exp(0)=1 for class0, exp(-2) for others*3
  const float exp0 = 1.f;
  const float exp_other = std::exp(-2.f);
  const float expected_conf = exp0 / (exp0 + 3 * exp_other);
  (void)e;

  auto result = postprocess_detections_rfdetr(dets.data(), logits.data(), 1, 4,
                                              {"ball", "unknown", "goalpost", "robot"}, {}, 0.1f, 416, 416);

  ASSERT_TRUE(result.count("ball") > 0);
  EXPECT_NEAR(result.at("ball")[0].rating, expected_conf, 1e-4f);
}

TEST(PostprocessDetectionsRfdetr, PerClassThreshold_DifferentCutoffsPerClass) {
  // Both detections have the same confidence (~0.968), which is above the
  // "robot" threshold (0.9) but below the "ball" threshold (0.98) — so the
  // ball detection must be dropped while the robot detection is kept.
  std::vector<float> dets = {
      0.5f, 0.5f, 0.1f, 0.1f,  // row 0: ball
      0.5f, 0.5f, 0.1f, 0.1f,  // row 1: robot
  };
  // Other-class logits are 0 (not a large negative number) so the dominant
  // logit alone controls the resulting confidence: softmax = e^L / (e^L + 3).
  std::vector<float> logits = {
      4.5f, 0.f, 0.f, 0.f,   // dominant class 0 ("ball")
      0.f,  0.f, 0.f, 4.5f,  // dominant class 3 ("robot")
  };
  std::unordered_map<std::string, float> class_conf_thresholds = {{"ball", 0.98f}, {"robot", 0.9f}};

  auto result =
      postprocess_detections_rfdetr(dets.data(), logits.data(), 2, 4, {"ball", "unknown", "goalpost", "robot"},
                                    class_conf_thresholds, 0.5f, 416, 416);

  EXPECT_TRUE(result["ball"].empty());
  ASSERT_FALSE(result["robot"].empty());
  EXPECT_EQ(result.at("robot").size(), 1u);
}

TEST(PostprocessDetectionsRfdetr, PerClassThreshold_UnlistedClassUsesDefault) {
  // "goalpost" has no dedicated entry in class_conf_thresholds, so it must
  // fall back to default_conf_thresh (0.5 here). Confidence ~0.475 is
  // rejected, ~0.870 is kept.
  std::vector<float> dets = {
      0.5f, 0.5f, 0.1f, 0.1f, 0.5f, 0.5f, 0.1f, 0.1f,
  };
  // Other-class logits are 0 so softmax = e^L / (e^L + 3), matching the
  // confidences noted above.
  std::vector<float> logits = {
      0.f, 0.f, 1.0f, 0.f,  // dominant class 2 ("goalpost"), conf ~0.475
      0.f, 0.f, 3.0f, 0.f,  // dominant class 2 ("goalpost"), conf ~0.870
  };
  std::unordered_map<std::string, float> class_conf_thresholds = {{"ball", 0.98f}, {"robot", 0.9f}};

  auto result =
      postprocess_detections_rfdetr(dets.data(), logits.data(), 2, 4, {"ball", "unknown", "goalpost", "robot"},
                                    class_conf_thresholds, 0.5f, 416, 416);

  ASSERT_TRUE(result.count("goalpost") > 0);
  EXPECT_EQ(result.at("goalpost").size(), 1u);
}

// ===========================================================================
// postprocess_line_mask_rfdetr
// ===========================================================================

TEST(PostprocessLineMaskRfdetr, HighLogit_AboveThreshold_Kept) {
  // A large positive logit -> sigmoid close to 1.0, well above threshold.
  std::vector<float> logits(4 * 4, 10.f);
  auto mask = postprocess_line_mask_rfdetr(logits.data(), 4, 4, 0.5f, 16, 16);

  EXPECT_EQ(mask.rows, 16);
  EXPECT_EQ(mask.cols, 16);
  EXPECT_EQ(cv::countNonZero(mask), 16 * 16);
}

TEST(PostprocessLineMaskRfdetr, LowLogit_BelowThreshold_Rejected) {
  // A large negative logit -> sigmoid close to 0.0, well below threshold.
  std::vector<float> logits(4 * 4, -10.f);
  auto mask = postprocess_line_mask_rfdetr(logits.data(), 4, 4, 0.5f, 16, 16);

  EXPECT_EQ(cv::countNonZero(mask), 0);
}

TEST(PostprocessLineMaskRfdetr, MixedLogits_ResizedAndThresholdedCorrectly) {
  // Left half of the 2x2 logit grid is confidently positive, right half
  // confidently negative -> after resize to 20x20, left half should be kept.
  std::vector<float> logits = {10.f, -10.f, 10.f, -10.f};
  auto mask = postprocess_line_mask_rfdetr(logits.data(), 2, 2, 0.5f, 20, 20);

  EXPECT_EQ(mask.rows, 20);
  EXPECT_EQ(mask.cols, 20);
  EXPECT_GT(cv::countNonZero(mask(cv::Rect(0, 0, 8, 20))), 0);
  EXPECT_EQ(cv::countNonZero(mask(cv::Rect(12, 0, 8, 20))), 0);
}

TEST(PostprocessLineMaskRfdetr, OutputTypeIsCV_8UC1) {
  std::vector<float> logits(4 * 4, 0.f);
  auto mask = postprocess_line_mask_rfdetr(logits.data(), 4, 4, 0.5f, 8, 8);
  EXPECT_EQ(mask.type(), CV_8UC1);
}

// ===========================================================================
// suppress_candidates
// ===========================================================================

TEST(SuppressCandidates, InflatesAndBlacksOutRegion) {
  cv::Mat mask(50, 50, CV_8UC1, cv::Scalar(255));
  std::vector<Candidate> candidates = {Candidate::from_x1y1x2y2(20, 20, 30, 30, 0.9f)};

  suppress_candidates(mask, candidates, /*margin_px=*/2);

  // Inside inflated box -> zeroed
  EXPECT_EQ(mask.at<uint8_t>(25, 25), 0);
  EXPECT_EQ(mask.at<uint8_t>(19, 19), 0);  // just inside the 2px margin
  // Outside inflated box -> untouched
  EXPECT_EQ(mask.at<uint8_t>(0, 0), 255);
  EXPECT_EQ(mask.at<uint8_t>(45, 45), 255);
}

TEST(SuppressCandidates, ClampsAtImageBorder_NoCrash) {
  cv::Mat mask(20, 20, CV_8UC1, cv::Scalar(255));
  // Candidate box mostly outside the image bounds.
  std::vector<Candidate> candidates = {Candidate::from_x1y1x2y2(-10, -10, 5, 5, 0.9f)};

  EXPECT_NO_THROW(suppress_candidates(mask, candidates, 5));
  EXPECT_EQ(mask.at<uint8_t>(0, 0), 0);
}
