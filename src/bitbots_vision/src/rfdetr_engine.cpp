#include <algorithm>
#include <bitbots_vision/rfdetr_engine.hpp>

#include "ggml_utils.hpp"

namespace bitbots_vision {

namespace {

bool is_vulkan(ggml_backend_dev_t device) {
  return std::string(ggml_backend_reg_name(ggml_backend_dev_backend_reg(device))) == "Vulkan";
}

std::unique_ptr<RfdetrEngine> create_for_device(const RfdetrModel& model, ggml_backend_dev_t device) {
  return is_vulkan(device) ? create_vulkan_engine(model, device) : create_graph_engine(model, device);
}

/// Lower values are preferred
int priority(ggml_backend_dev_t device) {
  switch (ggml_backend_dev_type(device)) {
    case GGML_BACKEND_DEVICE_TYPE_GPU:
      return is_vulkan(device) ? 0 : 2;
    case GGML_BACKEND_DEVICE_TYPE_IGPU:
      return is_vulkan(device) ? 1 : 3;
    default:
      return 4;
  }
}

}  // namespace

std::unique_ptr<RfdetrEngine> create_engine(const RfdetrModel& model, const std::string& device,
                                            const EngineProblemCallback& report) {
  std::vector<ggml_backend_dev_t> devices;
  std::string names;
  for (size_t i = 0; i < ggml_backend_dev_count(); ++i) {
    const ggml_backend_dev_t candidate = ggml_backend_dev_get(i);
    const std::string name = ggml_backend_dev_name(candidate);
    names += (names.empty() ? "" : ", ") + name;
    if (!device.empty() && name == device) {
      return create_for_device(model, candidate);  // No fallback, because this device was explicitly requested
    }
    const auto type = ggml_backend_dev_type(candidate);
    if (type == GGML_BACKEND_DEVICE_TYPE_GPU || type == GGML_BACKEND_DEVICE_TYPE_IGPU ||
        type == GGML_BACKEND_DEVICE_TYPE_CPU) {
      devices.push_back(candidate);
    }
  }
  if (!device.empty()) {
    throw std::runtime_error("there is no device '" + device + "', available devices: " + names);
  }

  std::stable_sort(devices.begin(), devices.end(), [](auto a, auto b) { return priority(a) < priority(b); });
  for (const ggml_backend_dev_t candidate : devices) {
    if (ggml_backend_dev_type(candidate) == GGML_BACKEND_DEVICE_TYPE_CPU) {
      report(
          EngineProblem::kSlow,
          "No usable GPU was found (it has to support Vulkan with 16-bit storage), the inference runs on the CPU and "
          "is much slower than intended");
      return create_for_device(model, candidate);
    }
    try {
      auto engine = create_for_device(model, candidate);
      // Some errors only occur when the device is used
      engine->set_image({cv::Mat(model.image_size, model.image_size, CV_8UC3, cv::Scalar::all(0)), PixelFormat::kBgr8});
      engine->run();
      return engine;
    } catch (const std::exception& e) {
      report(EngineProblem::kDeviceFailed, std::string("Device ") + ggml_backend_dev_name(candidate) + " (" +
                                               ggml_backend_dev_description(candidate) + ") failed: " + e.what());
    }
  }
  throw std::runtime_error("no device is able to run the model, available devices: " + names);
}

}  // namespace bitbots_vision
