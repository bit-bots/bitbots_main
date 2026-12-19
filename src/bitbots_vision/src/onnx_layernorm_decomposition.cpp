#include <bitbots_vision/onnx_layernorm_decomposition.hpp>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "onnx_model.hpp"

namespace bitbots_vision::onnx_rewrite {

namespace {

using Nodes = google::protobuf::RepeatedPtrField<pb::NodeProto>;

const pb::AttributeProto* find_attribute(const pb::NodeProto& node, const std::string& name) {
  for (const pb::AttributeProto& attribute : node.attribute()) {
    if (attribute.name() == name) {
      return &attribute;
    }
  }
  return nullptr;
}

pb::AttributeProto ints_attribute(const std::string& name, const std::vector<int64_t>& values) {
  pb::AttributeProto attribute;
  attribute.set_name(name);
  attribute.set_type(pb::AttributeProto::INTS);
  for (const int64_t value : values) {
    attribute.add_ints(value);
  }
  return attribute;
}

pb::AttributeProto int_attribute(const std::string& name, int64_t value) {
  pb::AttributeProto attribute;
  attribute.set_name(name);
  attribute.set_type(pb::AttributeProto::INT);
  attribute.set_i(value);
  return attribute;
}

pb::AttributeProto tensor_attribute(const std::string& name, pb::TensorProto::DataType data_type,
                                    const std::vector<int64_t>& dims, std::string raw_data) {
  pb::AttributeProto attribute;
  attribute.set_name(name);
  attribute.set_type(pb::AttributeProto::TENSOR);
  pb::TensorProto& tensor = *attribute.mutable_t();
  for (const int64_t dim : dims) {
    tensor.add_dims(dim);
  }
  tensor.set_data_type(data_type);
  tensor.set_raw_data(std::move(raw_data));
  return attribute;
}

void emit_node(Nodes& out, const std::string& op_type, const std::string& name, const std::vector<std::string>& inputs,
               const std::string& output, const std::vector<pb::AttributeProto>& attributes = {}) {
  pb::NodeProto& node = *out.Add();
  for (const std::string& input : inputs) {
    node.add_input(input);
  }
  node.add_output(output);
  node.set_name(name);
  node.set_op_type(op_type);
  for (const pb::AttributeProto& attribute : attributes) {
    *node.add_attribute() = attribute;
  }
}

/// Element types (`TensorProto.DataType`) of the named values of a graph, as
/// far as they can be determined without running full ONNX type inference.
using TypeMap = std::unordered_map<std::string, int32_t>;

TypeMap collect_types(const pb::GraphProto& graph) {
  TypeMap types;
  for (const pb::TensorProto& tensor : graph.initializer()) {
    if (tensor.has_data_type()) {
      types.emplace(tensor.name(), tensor.data_type());
    }
  }
  for (const auto* value_infos : {&graph.input(), &graph.output(), &graph.value_info()}) {
    for (const pb::ValueInfoProto& value_info : *value_infos) {
      if (value_info.type().tensor_type().has_elem_type()) {
        types.emplace(value_info.name(), value_info.type().tensor_type().elem_type());
      }
    }
  }
  for (const pb::NodeProto& node : graph.node()) {
    if (node.output().empty() || !is_default_domain(node.domain())) {
      continue;
    }
    if (node.op_type() == "Cast") {
      const auto* to = find_attribute(node, "to");
      if (to != nullptr && to->has_i()) {
        types.emplace(node.output(0), static_cast<int32_t>(to->i()));
      }
    } else if (node.op_type() == "Constant") {
      const auto* value = find_attribute(node, "value");
      if (value != nullptr && value->t().has_data_type()) {
        types.emplace(node.output(0), value->t().data_type());
      }
    }
  }
  return types;
}

/// Element type of a LayerNormalization node. Its inputs X, Scale and B all
/// share one type, so any of them identifies it.
std::optional<int32_t> layer_norm_type(const pb::NodeProto& node, const TypeMap& types) {
  for (const std::string& input : node.input()) {
    if (input.empty()) {
      continue;  // an omitted optional input
    }
    const auto it = types.find(input);
    if (it != types.end()) {
      return it->second;
    }
  }
  return std::nullopt;
}

/// First normalized dimension; the fallback is the default of the ONNX op.
int64_t layer_norm_axis(const pb::NodeProto& node) {
  const auto* axis = find_attribute(node, "axis");
  return axis != nullptr ? axis->i() : -1;
}

/// The fallback is the default of the ONNX op.
float layer_norm_epsilon(const pb::NodeProto& node) {
  const auto* epsilon = find_attribute(node, "epsilon");
  return epsilon != nullptr ? epsilon->f() : 1e-5f;
}

/// Whether all attributes of the LayerNormalization node are understood.
bool has_only_known_attributes(const pb::NodeProto& node) {
  for (const pb::AttributeProto& attribute : node.attribute()) {
    // stash_type only selects the internal compute precision, which the
    // decomposition does not need to honor.
    const bool known = (attribute.name() == "axis" && attribute.has_i()) ||
                       (attribute.name() == "epsilon" && attribute.has_f()) || attribute.name() == "stash_type";
    if (!known) {
      return false;
    }
  }
  return true;
}

/// Returns true if the node can be decomposed without knowing the input rank
/// and without dropping anything the graph depends on.
bool can_decompose(const pb::NodeProto& node) {
  if (!has_only_known_attributes(node) || layer_norm_axis(node) >= 0) {
    return false;
  }
  if (node.input_size() < 2 || node.input(0).empty() || node.input(1).empty() || node.output().empty() ||
      node.output(0).empty()) {
    return false;
  }
  // The optional Mean / InvStdDev outputs are not produced by the
  // decomposition, so only nodes that leave them unused are supported.
  for (int i = 1; i < node.output_size(); ++i) {
    if (!node.output(i).empty()) {
      return false;
    }
  }
  return true;
}

/// Appends the primitive-op equivalent of a LayerNormalization node:
///   mean = ReduceMean(x), d = x - mean, var = ReduceMean(d * d)
///   y    = d / Sqrt(var + epsilon) * scale (+ bias)
/// Like the ONNX op (with its default stash_type), the computation is done
/// in float32; inputs of other types are cast to float32 and the result is
/// cast back.
void emit_decomposition(Nodes& out, const pb::NodeProto& node, int32_t type, int index, int64_t opset) {
  const std::string base =
      (node.name().empty() ? node.output(0) : node.name()) + kDecomposedNodeTag + std::to_string(index) + "/";
  const auto name = [&base](const char* suffix) { return base + suffix; };

  const bool needs_cast = type != pb::TensorProto::FLOAT;
  const auto as_float = [&](const std::string& input, const char* suffix) {
    if (!needs_cast) {
      return input;
    }
    emit_node(out, "Cast", name(suffix), {input}, name(suffix), {int_attribute("to", pb::TensorProto::FLOAT)});
    return name(suffix);
  };

  // Normalize over all dimensions from `axis` to the last one.
  const int64_t axis = layer_norm_axis(node);
  std::vector<int64_t> axes;
  for (int64_t a = axis; a < 0; ++a) {
    axes.push_back(a);
  }

  // Since opset 18 ReduceMean takes `axes` as an input instead of an attribute.
  std::vector<pb::AttributeProto> reduce_attributes{ints_attribute("axes", axes)};
  std::vector<std::string> reduce_extra_inputs;
  if (opset >= 18) {
    std::string raw(axes.size() * sizeof(int64_t), '\0');
    std::memcpy(raw.data(), axes.data(), raw.size());
    emit_node(out, "Constant", name("axes"), {}, name("axes"),
              {tensor_attribute("value", pb::TensorProto::INT64, {static_cast<int64_t>(axes.size())}, raw)});
    reduce_attributes.clear();
    reduce_extra_inputs.push_back(name("axes"));
  }
  const auto reduce_inputs = [&reduce_extra_inputs](const std::string& data) {
    std::vector<std::string> inputs{data};
    inputs.insert(inputs.end(), reduce_extra_inputs.begin(), reduce_extra_inputs.end());
    return inputs;
  };

  const float epsilon = layer_norm_epsilon(node);
  std::string eps_raw(sizeof(float), '\0');
  std::memcpy(eps_raw.data(), &epsilon, sizeof(float));

  const std::string x = as_float(node.input(0), "x_float");
  const std::string scale = as_float(node.input(1), "scale_float");
  const bool has_bias = node.input_size() > 2 && !node.input(2).empty();
  const std::string bias = has_bias ? as_float(node.input(2), "bias_float") : std::string();
  const std::string& y = node.output(0);

  emit_node(out, "ReduceMean", name("mean"), reduce_inputs(x), name("mean"), reduce_attributes);
  emit_node(out, "Sub", name("centered"), {x, name("mean")}, name("centered"));
  emit_node(out, "Mul", name("squared"), {name("centered"), name("centered")}, name("squared"));
  emit_node(out, "ReduceMean", name("variance"), reduce_inputs(name("squared")), name("variance"), reduce_attributes);
  emit_node(out, "Constant", name("epsilon"), {}, name("epsilon"),
            {tensor_attribute("value", pb::TensorProto::FLOAT, {}, eps_raw)});
  emit_node(out, "Add", name("variance_eps"), {name("variance"), name("epsilon")}, name("variance_eps"));
  emit_node(out, "Sqrt", name("std"), {name("variance_eps")}, name("std"));
  emit_node(out, "Div", name("normalized"), {name("centered"), name("std")}, name("normalized"));

  const std::string result = needs_cast ? name("result") : y;
  if (has_bias) {
    emit_node(out, "Mul", name("scaled"), {name("normalized"), scale}, name("scaled"));
    emit_node(out, "Add", name("biased"), {name("scaled"), bias}, result);
  } else {
    emit_node(out, "Mul", name("scaled"), {name("normalized"), scale}, result);
  }
  if (needs_cast) {
    emit_node(out, "Cast", name("y_cast"), {result}, y, {int_attribute("to", type)});
  }
}

int64_t default_domain_opset(const pb::ModelProto& model) {
  for (const pb::OperatorSetIdProto& opset : model.opset_import()) {
    if (is_default_domain(opset.domain())) {
      return opset.version();
    }
  }
  return 0;
}

}  // namespace

bool is_precision_sensitive_layer(const std::string& layer_name) {
  if (layer_name.find(kDecomposedNodeTag) == std::string::npos) {
    return false;
  }
  for (const char* suffix : {"/squared", "/variance", "/variance_eps", "/std"}) {
    const size_t len = std::strlen(suffix);
    if (layer_name.size() >= len && layer_name.compare(layer_name.size() - len, len, suffix) == 0) {
      return true;
    }
  }
  return false;
}

LayerNormDecompositionResult decompose_layer_normalization(const std::string& serialized_model) {
  pb::ModelProto model = parse_model(serialized_model);
  pb::GraphProto& graph = *model.mutable_graph();
  const int64_t opset = default_domain_opset(model);
  const TypeMap types = collect_types(graph);

  LayerNormDecompositionResult result;
  Nodes nodes;
  nodes.Reserve(graph.node_size());
  for (pb::NodeProto& node : *graph.mutable_node()) {
    if (node.op_type() == "LayerNormalization" && is_default_domain(node.domain())) {
      const auto type = layer_norm_type(node, types);
      if (type && can_decompose(node)) {
        emit_decomposition(nodes, node, *type, result.num_decomposed, opset);
        ++result.num_decomposed;
        continue;
      }
      ++result.num_skipped;
    }
    nodes.Add(std::move(node));
  }
  graph.mutable_node()->Swap(&nodes);

  result.model = result.num_decomposed > 0 ? serialize_model(model) : serialized_model;
  return result;
}

}  // namespace bitbots_vision::onnx_rewrite
