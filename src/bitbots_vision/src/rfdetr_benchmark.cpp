// Measures the speed of the vision on this machine and compares its results with the generic implementation on the CPU.
#include <algorithm>
#include <bitbots_vision/rfdetr_engine.hpp>
#include <bitbots_vision/rfdetr_processing.hpp>
#include <chrono>
#include <cmath>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <vector>

namespace {

constexpr int kWarmup = 50;
constexpr int kIterations = 500;

/// Calls the function repeatedly and prints statistics of its duration
template <typename Function>
void measure(const std::string& name, Function function) {
  using Clock = std::chrono::steady_clock;
  std::vector<double> times;
  for (int i = 0; i < kWarmup + kIterations; ++i) {
    const auto start = Clock::now();
    function();
    if (i >= kWarmup) {
      times.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
    }
  }
  std::sort(times.begin(), times.end());
  std::cout << name << ": median " << times[times.size() / 2] << " ms, 95th percentile "
            << times[times.size() * 95 / 100] << " ms" << std::endl;
}

float largest_difference(const float* a, const float* b, int count) {
  float largest = 0.0f;
  for (int i = 0; i < count; ++i) {
    largest = std::max(largest, std::abs(a[i] - b[i]));
  }
  return largest;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 3 || argc > 4) {
    std::cerr << "Usage: rfdetr_benchmark <model.gguf> <image> [device]" << std::endl;
    return 1;
  }
  try {
    using namespace bitbots_vision;
    cv::setNumThreads(1);
    const cv::Mat image = cv::imread(argv[2]);
    if (image.empty()) {
      throw std::runtime_error(std::string("could not read the image ") + argv[2]);
    }
    const auto warn = [](const std::string& message) { std::cerr << "Warning: " << message << std::endl; };
    const RfdetrModel model(argv[1]);
    const auto engine = create_engine(model, argc > 3 ? argv[3] : "", warn);
    std::cout << "Device: " << engine->description() << std::endl;

    processing::PatchPreprocessor preprocessor(model.image_size, model.patch_size, model.windows);
    measure("Preprocessing", [&] { preprocessor.write_patches(image, engine->input()); });
    measure("Inference", [&] { engine->run(); });
    engine->print_timings();

    const auto reference = create_engine(model, "CPU", warn);
    preprocessor.write_patches(image, reference->input());
    reference->run();
    // The order of the queries depends on almost identical scores, so only the confident ones are compared
    int compared = 0;
    float box_difference = 0.0f;
    float score_difference = 0.0f;
    const int classes = model.class_count();
    for (int i = 0; i < model.queries; ++i) {
      const float* scores = reference->scores() + i * classes;
      if (*std::max_element(scores, scores + classes) < 2.0f) {
        continue;
      }
      int best = 0;
      float best_distance = INFINITY;
      for (int j = 0; j < model.queries; ++j) {
        const float distance = largest_difference(reference->boxes() + i * 4, engine->boxes() + j * 4, 4) +
                               largest_difference(scores, engine->scores() + j * classes, classes);
        if (distance < best_distance) {
          best_distance = distance;
          best = j;
        }
      }
      ++compared;
      box_difference =
          std::max(box_difference, largest_difference(reference->boxes() + i * 4, engine->boxes() + best * 4, 4));
      score_difference =
          std::max(score_difference, largest_difference(scores, engine->scores() + best * classes, classes));
    }
    std::cout << "Largest differences to the CPU: " << box_difference << " (normalized boxes), " << score_difference
              << " (class logits), of " << compared << " queries, "
              << largest_difference(reference->mask(), engine->mask(), model.mask_size() * model.mask_size())
              << " (line logits)" << std::endl;
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
