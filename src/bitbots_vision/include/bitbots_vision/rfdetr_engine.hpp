#pragma once

#include <bitbots_vision/rfdetr_model.hpp>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

struct ggml_backend_device;

namespace bitbots_vision {

/// Runs an RF-DETR model on a specific device.
class RfdetrEngine {
 public:
  virtual ~RfdetrEngine() = default;

  /// Host memory of the network input as half precision floats [tokens][patch_values], see PatchPreprocessor.
  /// The rows of the class tokens are zero and must not be modified.
  virtual uint16_t* input() = 0;

  /// Processes the current input. Throws if the device reports an error.
  virtual void run() = 0;

  // Results of the last run
  virtual const float* boxes() const = 0;   ///< Normalized center and size [queries][4]
  virtual const float* scores() const = 0;  ///< Class logits [queries][classes]
  virtual const float* mask() const = 0;    ///< Line logits [mask_size][mask_size]

  /// Name of the device and the used implementation
  virtual std::string description() const = 0;

  /// Prints the time spent in the individual kernels, if this is supported and enabled
  virtual void print_timings() const {}
};

/// Engine that uses the generic operations of ggml, so it works with every device. It is the reference for the results
/// of the optimized engines.
std::unique_ptr<RfdetrEngine> create_graph_engine(const RfdetrModel& model, ggml_backend_device* device);

/// Engine that uses kernels which are specialized for this model. The device must belong to the Vulkan backend of ggml.
std::unique_ptr<RfdetrEngine> create_vulkan_engine(const RfdetrModel& model, ggml_backend_device* device);

/// Creates the best engine for this machine.
///
/// @param device  Name of the ggml device that should be used, or an empty string to select it automatically
/// @param warn    Called with a description if a device is unusable, or if the engine is much slower than intended
std::unique_ptr<RfdetrEngine> create_engine(const RfdetrModel& model, const std::string& device,
                                            const std::function<void(const std::string&)>& warn);

}  // namespace bitbots_vision
