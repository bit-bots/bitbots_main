#pragma once

#include <onnx-ml.pb.h>  // generated from proto/onnx-ml.proto

#include <stdexcept>
#include <string>

/// Helpers shared by the rewrites of serialized ONNX models.
namespace bitbots_vision::onnx_rewrite {

namespace pb = bitbots_vision::onnx;

/// Throws std::runtime_error if the bytes are not an ONNX model with a graph.
/// The schema has no required fields, so e.g. the content of an empty file
/// parses successfully and has to be rejected explicitly.
inline pb::ModelProto parse_model(const std::string& serialized_model) {
  pb::ModelProto model;
  if (!model.ParseFromString(serialized_model)) {
    throw std::runtime_error("ONNX model could not be parsed");
  }
  if (!model.has_graph()) {
    throw std::runtime_error("ONNX model contains no graph");
  }
  return model;
}

inline std::string serialize_model(const pb::ModelProto& model) {
  std::string serialized;
  if (!model.SerializeToString(&serialized)) {
    throw std::runtime_error("Rewritten ONNX model could not be serialized");
  }
  return serialized;
}

inline bool is_default_domain(const std::string& domain) { return domain.empty() || domain == "ai.onnx"; }

}  // namespace bitbots_vision::onnx_rewrite
