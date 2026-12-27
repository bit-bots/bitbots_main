#include <algorithm>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <cmath>
#include <cstring>
#include <opencv2/imgproc.hpp>

namespace bitbots_vision::processing {

namespace {

/// Fixed point representation of the weights for the interpolation
constexpr int kOne = 2048;

/// Two neighboring source pixels, and the weight of the second one
struct SourcePosition {
  int first;
  int second;
  int weight;
};

std::vector<SourcePosition> source_positions(int source_size, int target_size) {
  std::vector<SourcePosition> positions;
  positions.reserve(static_cast<size_t>(target_size));
  const int unit = 2 * target_size;  // Positions are multiples of 1 / unit pixels
  for (int target = 0; target < target_size; ++target) {
    const int position = (2 * target + 1) * source_size - target_size;
    const int first = position / unit;
    if (position < 0) {
      positions.push_back({0, 0, 0});
    } else if (first + 1 >= source_size) {
      positions.push_back({source_size - 1, source_size - 1, 0});
    } else {
      positions.push_back({first, first + 1, (position % unit * kOne + target_size) / unit});
    }
  }
  return positions;
}

}  // namespace

void resize_bilinear(const ImageView& image, int size, cv::Mat& result) {
  CV_Assert(image.valid() && size > 0);
  const int channels = image.channels();
  result.create(size, size, CV_8UC(channels));
  const auto columns = source_positions(image.width, size);
  const auto lines = source_positions(image.height, size);
  for (int y = 0; y < size; ++y) {
    const SourcePosition& line = lines[static_cast<size_t>(y)];
    const uint8_t* line0 = image.data + static_cast<size_t>(line.first) * image.step;
    const uint8_t* line1 = image.data + static_cast<size_t>(line.second) * image.step;
    uint8_t* out = result.ptr<uint8_t>(y);
    for (const SourcePosition& column : columns) {
      const int x0 = column.first * channels;
      const int x1 = column.second * channels;
      for (int c = 0; c < channels; ++c) {
        const int value0 = line0[x0 + c] * (kOne - column.weight) + line0[x1 + c] * column.weight;
        const int value1 = line1[x0 + c] * (kOne - column.weight) + line1[x1 + c] * column.weight;
        const int sum = (((kOne - line.weight) * (value0 >> 4)) >> 16) + ((line.weight * (value1 >> 4)) >> 16);
        *out++ = static_cast<uint8_t>((sum + 2) >> 2);
      }
    }
  }
}

// ---------------------------------------------------------------------------
// PatchPreprocessor
// ---------------------------------------------------------------------------

PatchPreprocessor::PatchPreprocessor(int image_size, int patch_size, int windows)
    : image_size_(image_size), patch_size_(patch_size), windows_(windows) {
  // ImageNet normalization constants of the RGB channels
  static constexpr float kMean[3] = {0.485f, 0.456f, 0.406f};
  static constexpr float kStd[3] = {0.229f, 0.224f, 0.225f};
  CV_Assert(patch_size > 0 && windows > 0 && image_size % (patch_size * windows) == 0);

  for (int channel = 0; channel < 3; ++channel) {
    cv::Mat values(1, 256, CV_32FC1);
    for (int i = 0; i < 256; ++i) {
      values.at<float>(i) = (static_cast<float>(i) / 255.0f - kMean[channel]) / kStd[channel];
    }
    cv::Mat half;
    values.convertTo(half, CV_16F);
    std::memcpy(lookup_[channel].data(), half.data, sizeof(lookup_[channel]));
  }
}

void PatchPreprocessor::write_patches(const ImageView& image, uint16_t* rows) {
  CV_Assert(image.valid());
  const int channels = image.channels();
  resize_bilinear(image, image_size_, resized_);
  const int red = image.red_first() ? 0 : 2;
  const int blue = 2 - red;

  const int window_patches = image_size_ / patch_size_ / windows_;
  const int line_values = patch_size_ * 3;
  uint16_t* out = rows;
  for (int window = 0; window < windows_ * windows_; ++window) {
    out += patch_size_ * line_values;  // Class token
    const int window_y = window / windows_ * window_patches;
    const int window_x = window % windows_ * window_patches;
    for (int patch = 0; patch < window_patches * window_patches; ++patch) {
      const int y = (window_y + patch / window_patches) * patch_size_;
      const int x = (window_x + patch % window_patches) * patch_size_;
      for (int line = 0; line < patch_size_; ++line) {
        const uint8_t* in = resized_.ptr<uint8_t>(y + line) + x * channels;
        for (int i = 0; i < line_values; i += 3, in += channels) {
          out[i] = lookup_[0][in[red]];
          out[i + 1] = lookup_[1][in[1]];
          out[i + 2] = lookup_[2][in[blue]];
        }
        out += line_values;
      }
    }
  }
}

// ---------------------------------------------------------------------------
// postprocess_detections_rfdetr
// ---------------------------------------------------------------------------

std::unordered_map<std::string, std::vector<Candidate>> postprocess_detections_rfdetr(
    const float* dets, const float* logits, int64_t num_dets, int64_t num_classes,
    const std::vector<std::string>& class_names, const std::unordered_map<std::string, float>& class_conf_thresholds,
    float default_conf_thresh, int orig_h, int orig_w) {
  std::unordered_map<std::string, std::vector<Candidate>> result;

  for (int64_t i = 0; i < num_dets; ++i) {
    const float* logit_row = logits + i * num_classes;

    // Numerically stable softmax over this row.
    float max_logit = logit_row[0];
    for (int64_t c = 1; c < num_classes; ++c) {
      max_logit = std::max(max_logit, logit_row[c]);
    }
    float sum_exp = 0.f;
    int best_class = 0;
    float best_exp = -1.f;
    for (int64_t c = 0; c < num_classes; ++c) {
      const float e = std::exp(logit_row[c] - max_logit);
      sum_exp += e;
      if (e > best_exp) {
        best_exp = e;
        best_class = static_cast<int>(c);
      }
    }
    const float confidence = best_exp / sum_exp;

    if (best_class < 0 || best_class >= static_cast<int>(class_names.size())) {
      continue;
    }
    const std::string& class_name = class_names[static_cast<size_t>(best_class)];
    const auto thresh_it = class_conf_thresholds.find(class_name);
    const float conf_thresh = (thresh_it != class_conf_thresholds.end()) ? thresh_it->second : default_conf_thresh;
    if (confidence < conf_thresh) {
      continue;
    }

    const float* box = dets + i * 4;
    const float cx = box[0];
    const float cy = box[1];
    const float w = box[2];
    const float h = box[3];

    const float x1 = (cx - w / 2.f) * static_cast<float>(orig_w);
    const float y1 = (cy - h / 2.f) * static_cast<float>(orig_h);
    const float x2 = (cx + w / 2.f) * static_cast<float>(orig_w);
    const float y2 = (cy + h / 2.f) * static_cast<float>(orig_h);

    result[class_name].push_back(Candidate::from_x1y1x2y2(static_cast<int>(x1), static_cast<int>(y1),
                                                          static_cast<int>(x2), static_cast<int>(y2), confidence));
  }

  return result;
}

// ---------------------------------------------------------------------------
// postprocess_line_mask_rfdetr
// ---------------------------------------------------------------------------

cv::Mat postprocess_line_mask_rfdetr(const float* line_mask_logits, int mask_h, int mask_w, float threshold, int orig_h,
                                     int orig_w) {
  cv::Mat logits_mat(mask_h, mask_w, CV_32FC1, const_cast<float*>(line_mask_logits));

  cv::Mat exp_neg;
  cv::exp(-logits_mat, exp_neg);
  cv::Mat probs;
  cv::divide(1.0, exp_neg + 1.0, probs);  // sigmoid

  cv::Mat resized;
  cv::resize(probs, resized, cv::Size(orig_w, orig_h), 0, 0, cv::INTER_LINEAR);

  return resized > threshold;  // CV_8UC1, 0/255
}

// ---------------------------------------------------------------------------
// suppress_candidates
// ---------------------------------------------------------------------------

void suppress_candidates(cv::Mat& mask, const std::vector<Candidate>& candidates, int margin_px) {
  const cv::Rect image_bounds(0, 0, mask.cols, mask.rows);
  for (const auto& c : candidates) {
    cv::Rect box(c.x1 - margin_px, c.y1 - margin_px, c.width + 2 * margin_px, c.height + 2 * margin_px);
    box &= image_bounds;
    if (box.width > 0 && box.height > 0) {
      cv::rectangle(mask, box, cv::Scalar(0), cv::FILLED);
    }
  }
}

}  // namespace bitbots_vision::processing
