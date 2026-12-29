#pragma once

#include <bitbots_vision/image_view.hpp>
#include <bitbots_vision/rfdetr_model.hpp>
#include <functional>
#include <memory>
#include <string>

struct ggml_backend_device;

namespace bitbots_vision {

/// Runs an RF-DETR model on a specific device.
class RfdetrEngine {
 public:
  virtual ~RfdetrEngine() = default;

  /// Sets the image for the next runs. Throws if it is invalid, or if the device reports an error.
  ///
  /// @param image   The aspect ratio is ignored, see PatchPreprocessor
  /// @param memory  Allows the device to read the image directly from the memory that contains it. In this case, the
  /// image
  ///                must not be modified until the run is finished. The engine owns the memory until the next image is
  ///                set.
  virtual void set_image(const ImageView& image, const ImageMemory& memory = {}) = 0;

  /// Whether the device reads the current image directly from the provided memory, so there is no copy of it
  virtual bool uses_image_memory() const = 0;

  /// Processes the current image. Throws if there is none, or if the device reports an error.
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
/// Throws if they don't support the dimensions of the model.
std::unique_ptr<RfdetrEngine> create_vulkan_engine(const RfdetrModel& model, ggml_backend_device* device);

enum class EngineProblem {
  kSlow,          ///< There is no GPU, so the engine is much slower than intended
  kDeviceFailed,  ///< A device can't be used because of an error, so the next one is tried
};
using EngineProblemCallback = std::function<void(EngineProblem, const std::string& message)>;

/// Creates the best engine for this machine. If a GPU causes an error, the next device is used, and finally the CPU.
/// Its errors are not handled, as there is no alternative.
///
/// @param device  Name of the ggml device that should be used, or an empty string to select it automatically. There is
/// no
///                fallback for an explicitly requested device.
/// @param report  Called for every problem that does not prevent the creation of an engine
std::unique_ptr<RfdetrEngine> create_engine(const RfdetrModel& model, const std::string& device,
                                            const EngineProblemCallback& report);

}  // namespace bitbots_vision
