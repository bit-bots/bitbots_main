#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <bitbots_vision/sanity_check.hpp>
#include <cmath>
#include <iomanip>
#include <opencv2/imgcodecs.hpp>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace bitbots_vision {

namespace {

struct RestoreConfigGuard {
  RfdetrHandlerInterface& handler;
  const RfdetrConfig& restore_cfg;
  ~RestoreConfigGuard() { handler.reconfigure(restore_cfg); }
};

/// Greedy 1-to-1 matching by highest IoU between `expected` and `actual`.
/// Returns pairs of (expected_idx, actual_idx, iou) for every matched pair.
struct BoxMatch {
  size_t expected_idx;
  size_t actual_idx;
  float iou;
};

std::vector<BoxMatch> match_boxes_by_iou(const std::vector<Candidate>& expected, const std::vector<Candidate>& actual) {
  struct Edge {
    size_t e;
    size_t a;
    float iou;
  };
  std::vector<Edge> edges;
  edges.reserve(expected.size() * actual.size());
  for (size_t e = 0; e < expected.size(); ++e) {
    for (size_t a = 0; a < actual.size(); ++a) {
      edges.push_back({e, a, box_iou(expected[e], actual[a])});
    }
  }
  std::sort(edges.begin(), edges.end(), [](const Edge& lhs, const Edge& rhs) { return lhs.iou > rhs.iou; });

  std::vector<bool> used_e(expected.size(), false);
  std::vector<bool> used_a(actual.size(), false);
  std::vector<BoxMatch> matches;
  for (const auto& edge : edges) {
    if (!used_e[edge.e] && !used_a[edge.a]) {
      used_e[edge.e] = true;
      used_a[edge.a] = true;
      matches.push_back({edge.e, edge.a, edge.iou});
    }
  }
  return matches;
}

int max_coord_diff(const Candidate& a, const Candidate& b) {
  return std::max({std::abs(a.x1 - b.x1), std::abs(a.y1 - b.y1), std::abs(a.x2() - b.x2()), std::abs(a.y2() - b.y2())});
}

std::string format_box(const Candidate& c) {
  std::ostringstream oss;
  oss << "[" << c.x1 << "," << c.y1 << "," << c.x2() << "," << c.y2() << "]";
  return oss.str();
}

std::vector<std::string> sorted_gt_classes(const SanityCheckGroundTruth& gt) {
  std::vector<std::string> classes;
  classes.reserve(gt.detections.size());
  for (const auto& [cls, _] : gt.detections) {
    classes.push_back(cls);
  }
  std::sort(classes.begin(), classes.end());
  return classes;
}

}  // namespace

// ---------------------------------------------------------------------------
// SanityCheckGroundTruth::load_from
// ---------------------------------------------------------------------------

SanityCheckGroundTruth SanityCheckGroundTruth::load_from(const std::filesystem::path& fixture_dir) {
  const std::filesystem::path yaml_path = fixture_dir / "ground_truth.yaml";
  if (!std::filesystem::exists(yaml_path)) {
    throw std::runtime_error("Sanity check ground truth YAML not found: " + yaml_path.string());
  }

  YAML::Node root = YAML::LoadFile(yaml_path.string());
  if (!root["image"] || !root["image"].IsScalar()) {
    throw std::runtime_error("Sanity check ground_truth.yaml missing scalar 'image' field");
  }

  SanityCheckGroundTruth gt;
  const std::filesystem::path img_path = fixture_dir / root["image"].as<std::string>();
  gt.bgr_image = cv::imread(img_path.string(), cv::IMREAD_COLOR);
  if (gt.bgr_image.empty()) {
    throw std::runtime_error("Failed to load sanity check image: " + img_path.string());
  }

  if (root["line_mask"] && root["line_mask"].IsScalar()) {
    const std::string mask_rel = root["line_mask"].as<std::string>();
    if (!mask_rel.empty()) {
      const std::filesystem::path mask_path = fixture_dir / mask_rel;
      gt.line_mask = cv::imread(mask_path.string(), cv::IMREAD_GRAYSCALE);
      if (gt.line_mask.empty()) {
        throw std::runtime_error("Failed to load sanity check line mask: " + mask_path.string());
      }
      if (gt.line_mask.size() != gt.bgr_image.size()) {
        throw std::runtime_error("Sanity check line mask dimensions do not match image dimensions");
      }
    }
  }

  if (!root["detections"] || !root["detections"].IsMap()) {
    throw std::runtime_error("Sanity check ground_truth.yaml missing map 'detections' field");
  }

  for (const auto& entry : root["detections"]) {
    const std::string cls = entry.first.as<std::string>();
    const YAML::Node& boxes = entry.second;
    if (!boxes.IsSequence()) {
      throw std::runtime_error("Sanity check detections for class '" + cls + "' must be a sequence");
    }
    std::vector<Candidate> parsed;
    for (const auto& box : boxes) {
      if (!box.IsSequence() || box.size() != 4) {
        throw std::runtime_error("Sanity check box for class '" + cls + "' must have 4 coordinates [x1,y1,x2,y2]");
      }
      parsed.push_back(Candidate::from_x1y1x2y2(box[0].as<int>(), box[1].as<int>(), box[2].as<int>(), box[3].as<int>(),
                                                /*rating=*/1.0f));
    }
    gt.detections[cls] = std::move(parsed);
  }

  return gt;
}

// ---------------------------------------------------------------------------
// Metrics
// ---------------------------------------------------------------------------

float box_iou(const Candidate& a, const Candidate& b) {
  const int ix1 = std::max(a.x1, b.x1);
  const int iy1 = std::max(a.y1, b.y1);
  const int ix2 = std::min(a.x2(), b.x2());
  const int iy2 = std::min(a.y2(), b.y2());
  const int iw = std::max(0, ix2 - ix1);
  const int ih = std::max(0, iy2 - iy1);
  const int64_t inter = static_cast<int64_t>(iw) * static_cast<int64_t>(ih);
  const int64_t area_a = static_cast<int64_t>(std::max(0, a.width)) * static_cast<int64_t>(std::max(0, a.height));
  const int64_t area_b = static_cast<int64_t>(std::max(0, b.width)) * static_cast<int64_t>(std::max(0, b.height));
  const int64_t uni = area_a + area_b - inter;
  if (uni <= 0) {
    return 0.f;
  }
  return static_cast<float>(inter) / static_cast<float>(uni);
}

float mask_dice(const cv::Mat& a, const cv::Mat& b) {
  if (a.empty() && b.empty()) {
    return 1.f;
  }
  if (a.empty() || b.empty() || a.size() != b.size() || a.type() != CV_8UC1 || b.type() != CV_8UC1) {
    return 0.f;
  }
  const cv::Mat a_bin = a > 0;
  const cv::Mat b_bin = b > 0;
  const int nz_a = cv::countNonZero(a_bin);
  const int nz_b = cv::countNonZero(b_bin);
  if (nz_a == 0 && nz_b == 0) {
    return 1.f;
  }
  cv::Mat inter;
  cv::bitwise_and(a_bin, b_bin, inter);
  const int nz_inter = cv::countNonZero(inter);
  return static_cast<float>(2.0 * nz_inter / static_cast<double>(nz_a + nz_b));
}

float mask_iou(const cv::Mat& a, const cv::Mat& b) {
  if (a.empty() && b.empty()) {
    return 1.f;
  }
  if (a.empty() || b.empty() || a.size() != b.size() || a.type() != CV_8UC1 || b.type() != CV_8UC1) {
    return 0.f;
  }
  const cv::Mat a_bin = a > 0;
  const cv::Mat b_bin = b > 0;
  cv::Mat inter;
  cv::Mat uni;
  cv::bitwise_and(a_bin, b_bin, inter);
  cv::bitwise_or(a_bin, b_bin, uni);
  const int nz_uni = cv::countNonZero(uni);
  if (nz_uni == 0) {
    return 1.f;
  }
  return static_cast<float>(cv::countNonZero(inter)) / static_cast<float>(nz_uni);
}

// ---------------------------------------------------------------------------
// Summary formatting
// ---------------------------------------------------------------------------

std::string SanityCheckReport::summary() const {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4);
  oss << "ok=" << (ok ? "true" : "false") << " gt_ok=" << (ground_truth_ok ? "true" : "false")
      << " (min_gt_iou=" << min_gt_box_iou << ", gt_line_dice=" << gt_line_mask_dice << ")";
  if (cpu_equivalence_checked) {
    oss << " cpu_eq_ok=" << (cpu_equivalence_ok ? "true" : "false")
        << " (bit_exact=" << (cpu_bit_exact ? "true" : "false") << ", max_box_px_diff=" << max_cpu_box_px_diff
        << ", min_box_iou=" << min_cpu_box_iou << ", max_rating_diff=" << std::setprecision(5) << max_cpu_rating_diff
        << std::setprecision(4) << ", line_diff_px=" << cpu_line_mask_diff_px << ", line_iou=" << cpu_line_mask_iou
        << ")";
  } else {
    oss << " cpu_eq_checked=false";
  }
  return oss.str();
}

// ---------------------------------------------------------------------------
// Snapshot capture
// ---------------------------------------------------------------------------

SanityCheckSnapshot capture_sanity_snapshot(RfdetrHandlerInterface& handler, const cv::Mat& bgr_image,
                                            const std::vector<std::string>& classes, const RfdetrConfig& eval_cfg,
                                            const RfdetrConfig& restore_cfg) {
  RestoreConfigGuard guard{handler, restore_cfg};
  handler.reconfigure(eval_cfg);
  handler.set_image(bgr_image);
  handler.predict();

  SanityCheckSnapshot snap;
  for (const auto& cls : classes) {
    snap.detections[cls] = Candidate::sort_by_rating(handler.get_detection_candidates_for(cls));
  }
  snap.line_mask = handler.get_line_mask().clone();
  return snap;
}

// ---------------------------------------------------------------------------
// Evaluation
// ---------------------------------------------------------------------------

SanityCheckReport evaluate_sanity_check(const SanityCheckGroundTruth& gt, const SanityCheckSnapshot& active,
                                        const std::optional<SanityCheckSnapshot>& cpu_ref,
                                        const SanityCheckConfig& cfg) {
  SanityCheckReport report;
  report.ground_truth_ok = true;
  report.min_gt_box_iou = 1.f;

  const auto classes = sorted_gt_classes(gt);

  // 1. Approximate ground-truth check (model-update friendly).
  for (const auto& cls : classes) {
    const auto& gt_boxes = gt.detections.at(cls);
    const auto act_it = active.detections.find(cls);
    const std::vector<Candidate> empty_cands;
    const auto& act_boxes = (act_it != active.detections.end()) ? act_it->second : empty_cands;

    if (static_cast<int>(act_boxes.size()) >
        static_cast<int>(gt_boxes.size()) + cfg.gt_max_extra_detections_per_class) {
      report.ground_truth_ok = false;
      report.failures.push_back(
          "GT check failed for '" + cls + "': got " + std::to_string(act_boxes.size()) +
          " detections, expected at most " +
          std::to_string(static_cast<int>(gt_boxes.size()) + cfg.gt_max_extra_detections_per_class));
    }

    const auto matches = match_boxes_by_iou(gt_boxes, act_boxes);
    std::vector<float> matched_iou(gt_boxes.size(), 0.f);
    for (const auto& m : matches) {
      matched_iou[m.expected_idx] = m.iou;
    }

    for (size_t i = 0; i < gt_boxes.size(); ++i) {
      report.min_gt_box_iou = std::min(report.min_gt_box_iou, matched_iou[i]);
      if (matched_iou[i] < cfg.gt_min_box_iou) {
        report.ground_truth_ok = false;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(3) << "GT check failed for '" << cls << "' box "
            << format_box(gt_boxes[i]) << ": best matched IoU " << matched_iou[i] << " < threshold "
            << cfg.gt_min_box_iou;
        report.failures.push_back(oss.str());
      }
    }
  }

  if (!gt.line_mask.empty()) {
    report.gt_line_mask_dice = mask_dice(active.line_mask, gt.line_mask);
    if (report.gt_line_mask_dice < cfg.gt_min_line_mask_dice) {
      report.ground_truth_ok = false;
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(3) << "GT line_mask check failed: Dice " << report.gt_line_mask_dice
          << " < threshold " << cfg.gt_min_line_mask_dice
          << " (active_nz=" << (active.line_mask.empty() ? 0 : cv::countNonZero(active.line_mask)) << ")";
      report.failures.push_back(oss.str());
    }
  } else {
    report.gt_line_mask_dice = 1.f;
  }

  // 2. CPU-vs-runner equivalence check.
  if (cpu_ref.has_value()) {
    report.cpu_equivalence_checked = true;
    report.cpu_equivalence_ok = true;
    report.cpu_bit_exact = true;

    for (const auto& cls : classes) {
      const auto act_it = active.detections.find(cls);
      const auto cpu_it = cpu_ref->detections.find(cls);
      const std::vector<Candidate> empty_cands;
      const auto& act_boxes = (act_it != active.detections.end()) ? act_it->second : empty_cands;
      const auto& cpu_boxes = (cpu_it != cpu_ref->detections.end()) ? cpu_it->second : empty_cands;

      if (act_boxes.size() != cpu_boxes.size()) {
        report.cpu_bit_exact = false;
        report.cpu_equivalence_ok = false;
        report.failures.push_back("CPU-vs-GPU count mismatch for '" + cls + "': runner=" +
                                  std::to_string(act_boxes.size()) + " vs cpu=" + std::to_string(cpu_boxes.size()));
        continue;
      }

      const auto matches = match_boxes_by_iou(cpu_boxes, act_boxes);
      for (const auto& m : matches) {
        const Candidate& c_cpu = cpu_boxes[m.expected_idx];
        const Candidate& c_act = act_boxes[m.actual_idx];
        const int px_diff = max_coord_diff(c_cpu, c_act);
        const float r_diff = std::fabs(c_cpu.rating - c_act.rating);

        report.max_cpu_box_px_diff = std::max(report.max_cpu_box_px_diff, px_diff);
        report.min_cpu_box_iou = std::min(report.min_cpu_box_iou, m.iou);
        report.max_cpu_rating_diff = std::max(report.max_cpu_rating_diff, r_diff);

        if (px_diff != 0 || r_diff != 0.f) {
          report.cpu_bit_exact = false;
        }

        const bool failed = cfg.require_bit_exact_cpu_match
                                ? (px_diff != 0 || r_diff != 0.f)
                                : (px_diff > cfg.max_cpu_box_px_diff || m.iou < cfg.min_cpu_box_iou ||
                                   r_diff > cfg.max_cpu_rating_diff);
        if (failed) {
          report.cpu_equivalence_ok = false;
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(5) << "CPU-vs-GPU detection mismatch for '" << cls
              << "': cpu=" << format_box(c_cpu) << " (r=" << c_cpu.rating << ") vs runner=" << format_box(c_act)
              << " (r=" << c_act.rating << ", px_diff=" << px_diff << ", iou=" << std::setprecision(3) << m.iou << ")";
          report.failures.push_back(oss.str());
        }
      }
    }

    // Compare line masks when either runner produced one.
    if (!active.line_mask.empty() || !cpu_ref->line_mask.empty()) {
      if (active.line_mask.empty() || cpu_ref->line_mask.empty() ||
          active.line_mask.size() != cpu_ref->line_mask.size() || active.line_mask.type() != CV_8UC1 ||
          cpu_ref->line_mask.type() != CV_8UC1) {
        report.cpu_bit_exact = false;
        report.cpu_equivalence_ok = false;
        report.cpu_line_mask_iou = 0.f;
        report.failures.push_back("CPU-vs-GPU line_mask shape/presence mismatch");
      } else {
        const cv::Mat act_bin = active.line_mask > 0;
        const cv::Mat cpu_bin = cpu_ref->line_mask > 0;
        cv::Mat xor_diff;
        cv::bitwise_xor(act_bin, cpu_bin, xor_diff);
        report.cpu_line_mask_diff_px = cv::countNonZero(xor_diff);
        report.cpu_line_mask_iou = mask_iou(act_bin, cpu_bin);

        const size_t total_px = static_cast<size_t>(act_bin.rows) * static_cast<size_t>(act_bin.cols);
        const float diff_frac =
            (total_px > 0) ? (static_cast<float>(report.cpu_line_mask_diff_px) / static_cast<float>(total_px)) : 0.f;

        if (report.cpu_line_mask_diff_px != 0) {
          report.cpu_bit_exact = false;
        }

        const bool failed = cfg.require_bit_exact_cpu_match ? (report.cpu_line_mask_diff_px != 0)
                                                            : (report.cpu_line_mask_iou < cfg.min_cpu_line_mask_iou ||
                                                               diff_frac > cfg.max_cpu_line_mask_diff_fraction);
        if (failed) {
          report.cpu_equivalence_ok = false;
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(4)
              << "CPU-vs-GPU line_mask mismatch: diff_px=" << report.cpu_line_mask_diff_px << " ("
              << (diff_frac * 100.f) << "%), IoU=" << report.cpu_line_mask_iou
              << " (cpu_nz=" << cv::countNonZero(cpu_bin) << ", runner_nz=" << cv::countNonZero(act_bin) << ")";
          report.failures.push_back(oss.str());
        }
      }
    }
  } else {
    report.cpu_equivalence_checked = false;
    report.cpu_equivalence_ok = true;
  }

  report.ok = report.ground_truth_ok && report.cpu_equivalence_ok;
  return report;
}

SanityCheckReport run_startup_sanity_check(RfdetrHandlerInterface& active_handler,
                                           RfdetrHandlerInterface* cpu_reference_handler,
                                           const SanityCheckGroundTruth& gt, const RfdetrConfig& restore_cfg,
                                           const SanityCheckConfig& cfg) {
  const auto classes = sorted_gt_classes(gt);
  const auto active_snap =
      capture_sanity_snapshot(active_handler, gt.bgr_image, classes, cfg.inference_config, restore_cfg);

  std::optional<SanityCheckSnapshot> cpu_snap;
  if (cpu_reference_handler != nullptr) {
    cpu_snap =
        capture_sanity_snapshot(*cpu_reference_handler, gt.bgr_image, classes, cfg.inference_config, restore_cfg);
  }
  return evaluate_sanity_check(gt, active_snap, cpu_snap, cfg);
}

}  // namespace bitbots_vision
