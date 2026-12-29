#pragma once

#include <ggml-alloc.h>
#include <ggml-backend.h>
#include <ggml.h>

#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace bitbots_vision {

template <auto Function>
struct Deleter {
  template <typename T>
  void operator()(T* pointer) const {
    Function(pointer);
  }
};

using ContextPtr = std::unique_ptr<ggml_context, Deleter<ggml_free>>;
using BackendPtr = std::unique_ptr<ggml_backend, Deleter<ggml_backend_free>>;
using BufferPtr = std::unique_ptr<ggml_backend_buffer, Deleter<ggml_backend_buffer_free>>;
using AllocatorPtr = std::unique_ptr<ggml_gallocr, Deleter<ggml_gallocr_free>>;

/// Creates a context that only holds the description of tensors, but not their data
inline ContextPtr make_context(size_t max_tensors, size_t max_nodes = 0) {
  const size_t size =
      ggml_tensor_overhead() * max_tensors + (max_nodes > 0 ? ggml_graph_overhead_custom(max_nodes, false) : 0);
  ContextPtr context(ggml_init({size, nullptr, /*no_alloc=*/true}));
  if (!context) {
    throw std::runtime_error("could not create a ggml context");
  }
  return context;
}

inline BackendPtr make_backend(ggml_backend_dev_t device) {
  BackendPtr backend(ggml_backend_dev_init(device, nullptr));
  if (!backend) {
    throw std::runtime_error(std::string("could not initialize the device ") + ggml_backend_dev_name(device));
  }
  return backend;
}

/// Uploads weights and verifies them. Some combinations of Linux kernels, CPUs and GPUs are known to corrupt uploads
/// silently, which results in a model that runs without errors, but detects nothing.
inline void upload(ggml_tensor* tensor, const void* data) {
  const size_t size = ggml_nbytes(tensor);
  std::vector<uint8_t> check(size);
  for (int attempt = 0; attempt < 3; ++attempt) {
    ggml_backend_tensor_set(tensor, data, 0, size);
    ggml_backend_tensor_get(tensor, check.data(), 0, size);
    if (std::memcmp(check.data(), data, size) == 0) {
      return;
    }
  }
  throw std::runtime_error(std::string("the device memory of tensor '") + ggml_get_name(tensor) +
                           "' differs from the uploaded data");
}

}  // namespace bitbots_vision
