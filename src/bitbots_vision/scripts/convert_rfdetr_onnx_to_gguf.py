#!/usr/bin/env python3
"""Converts an RF-DETR ONNX export (with line-segmentation head) to the GGUF file used by bitbots_vision.

The conversion is lossless: weight matrices keep the precision they are stored with in the export. Only small tensors
(biases, norms, constants) are widened to float32. Tensors are renamed, reordered and constant-folded, so that the
inference engine has less work to do at runtime, see ``rfdetr_model.cpp`` for the consuming side.

The dependencies are not part of the workspace environment, run the script with:

    pixi exec -s python=3.12 -s numpy -s onnx -s gguf -s pyyaml \
        python src/bitbots_vision/scripts/convert_rfdetr_onnx_to_gguf.py <model_dir> <output.gguf>

``model_dir`` must contain ``onnx/rfdetr.onnx`` and ``model_config.yaml``.
"""

import argparse
from pathlib import Path

import gguf
import numpy as np
import onnx
import yaml
from onnx import numpy_helper

ARCH = "rfdetr"
# Increment whenever the tensor layout or the metadata change incompatibly. Must match kFormatVersion in rfdetr_model.cpp
FORMAT_VERSION = 1

ENCODER = "backbone.0.encoder.encoder."
PROJECTOR = "backbone.0.projector.stages.0."
DECODER = "transformer.decoder."


class OnnxModel:
    """Provides access to the weights of an ONNX graph, whose initializers partially lost their names in the export."""

    def __init__(self, path: Path):
        graph = onnx.load(str(path)).graph
        self.nodes = {node.name: node for node in graph.node}
        self.initializers = {init.name: init for init in graph.initializer}
        self.producers = {output: node for node in graph.node for output in node.output}
        self.consumers: dict[str, list[onnx.NodeProto]] = {}
        for node in graph.node:
            for name in node.input:
                self.consumers.setdefault(name, []).append(node)
        self.input_shape = [d.dim_value for d in graph.input[0].type.tensor_type.shape.dim]

    def get(self, name: str) -> np.ndarray:
        if name not in self.initializers:
            raise KeyError(f"The ONNX model has no initializer '{name}'. Is it a different RF-DETR variant?")
        return numpy_helper.to_array(self.initializers[name])

    def constant_input(self, node: onnx.NodeProto) -> np.ndarray:
        """Returns the only constant input of a node."""
        names = [name for name in node.input if name in self.initializers]
        if len(names) != 1:
            raise ValueError(f"Expected exactly one constant input for node '{node.name}', got {names}")
        return self.get(names[0])

    def bias_and_weight(self, add: onnx.NodeProto) -> tuple[np.ndarray, np.ndarray]:
        """Returns the bias and the [out, in] weight of the linear layer that ends with the given Add node."""
        bias = self.constant_input(add)
        matmul = next(self.producers[name] for name in add.input if name in self.producers)
        if matmul.op_type == "Split":  # Fused query, key and value projection
            matmul = self.producers[matmul.input[0]]
        if matmul.op_type != "MatMul":
            raise ValueError(f"Expected a MatMul in front of '{add.name}', got {matmul.op_type}")
        return bias, self.constant_input(matmul).T

    def linear(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        """Returns the bias and the [out, in] weight of the linear layer with the given PyTorch module name."""
        (add,) = self.consumers[f"{name}.bias"]
        return self.bias_and_weight(add)

    def scalar(self, node_name: str) -> float:
        """Returns the scalar constant used by a node."""
        return float(self.constant_input(self.nodes[node_name]).item())

    def epsilon(self, weight_name: str) -> float:
        (node,) = {n.name: n for n in self.consumers[weight_name]}.values()
        return next(a.f for a in node.attribute if a.name == "epsilon")


class Converter:
    def __init__(self, model: OnnxModel, writer: gguf.GGUFWriter):
        self.model = model
        self.writer = writer

    def matrix(self, name: str, data: np.ndarray):
        """Adds a weight matrix without changing its precision."""
        self.writer.add_tensor(name, np.ascontiguousarray(data))

    def small(self, name: str, data: np.ndarray):
        """Adds a small tensor as float32, which contains every float16 value exactly."""
        if not np.all(np.isfinite(data)):
            raise ValueError(f"Tensor '{name}' contains non-finite values")
        self.writer.add_tensor(name, np.ascontiguousarray(data, dtype=np.float32))

    def linear(self, name: str, onnx_name: str):
        bias, weight = self.model.linear(onnx_name)
        self.matrix(f"{name}.weight", weight)
        self.small(f"{name}.bias", bias)

    def norm(self, name: str, onnx_name: str):
        self.small(f"{name}.weight", self.model.get(f"{onnx_name}.weight"))
        self.small(f"{name}.bias", self.model.get(f"{onnx_name}.bias"))

    def embeddings(self, image_size: int, patch: int, windows: int, dim: int):
        """Patch embedding as linear layer, plus everything that is added to the tokens in windowed token order."""
        grid = image_size // patch
        weight = self.model.get(f"{ENCODER}embeddings.patch_embeddings.projection.weight")
        bias = self.model.get(f"{ENCODER}embeddings.patch_embeddings.projection.bias").astype(np.float32)
        # The engine provides the values of a patch in the memory layout of an RGB image
        self.matrix("enc.patch.weight", weight.transpose(0, 2, 3, 1).reshape(dim, -1))

        position = self.model.get(f"{ENCODER}embeddings.position_embeddings")[0].astype(np.float32)
        cls = self.model.get("/backbone/backbone.0/encoder/encoder/embeddings/Expand_output_0")[0, 0]
        cls = cls.astype(np.float32) + position[0]
        size = grid // windows
        patches = (position[1:] + bias).reshape(windows, size, windows, size, dim).transpose(0, 2, 1, 3, 4)
        patches = patches.reshape(windows**2, size**2, dim)
        # The class token is computed from an all-zero patch, so that it only consists of this embedding
        self.small("enc.embedding", np.concatenate([np.tile(cls, (windows**2, 1, 1)), patches], axis=1))

    def encoder(self, layers: int):
        for i in range(layers):
            src, dst = f"{ENCODER}encoder.layer.{i}.", f"enc.{i}."
            self.norm(f"{dst}norm1", f"{src}norm1")
            attention = f"{src}attention.attention."
            biases, weights = zip(*(self.model.linear(attention + n) for n in ("query", "key", "value")), strict=True)
            if weights[0].shape[0] == 3 * weights[0].shape[1]:  # The export already fused the projections
                weight = weights[0]
            else:
                weight = np.concatenate(weights)
            self.matrix(f"{dst}qkv.weight", weight)
            self.small(f"{dst}qkv.bias", np.concatenate(biases))
            self.linear(f"{dst}attn_out", f"{src}attention.output.dense")
            self.small(f"{dst}scale1", self.model.get(f"{src}layer_scale1.lambda1"))
            self.norm(f"{dst}norm2", f"{src}norm2")
            self.linear(f"{dst}fc1", f"{src}mlp.fc1")
            self.linear(f"{dst}fc2", f"{src}mlp.fc2")
            self.small(f"{dst}scale2", self.model.get(f"{src}layer_scale2.lambda1"))
        self.norm("enc.norm", f"{ENCODER}layernorm")

    def projector(self, blocks: int):
        for name in ("cv1", "cv2"):
            weight = self.model.get(f"{PROJECTOR}0.{name}.conv.weight")
            self.matrix(f"proj.{name}.weight", weight.reshape(weight.shape[0], -1))
            self.norm(f"proj.{name}.norm", f"{PROJECTOR}0.{name}.bn")
        for i in range(blocks):
            for name in ("cv1", "cv2"):
                src, dst = f"{PROJECTOR}0.m.{i}.{name}.", f"proj.{i}.{name}."
                self.matrix(f"{dst}weight", self.model.get(f"{src}conv.weight"))
                self.norm(f"{dst}norm", f"{src}bn")
        self.norm("proj.norm", f"{PROJECTOR}1")

    def proposals(self):
        """Query selection. The anchors are constant, because every position of the feature map is valid."""
        if self.model.get("/transformer/Not_2_output_0").any():
            raise ValueError("The export masks out some proposals, which is not supported by the engine")
        self.linear("prop.proj", "transformer.enc_output.0")
        self.norm("prop.norm", "transformer.enc_output_norm.0")
        self.linear("prop.class", "transformer.enc_out_class_embed.0")
        for i in range(3):
            self.linear(f"prop.box.{i}", f"transformer.enc_out_bbox_embed.0.layers.{i}")
        size = self.model.get("/transformer/Slice_2_output_0")[0]
        center = self.model.get("/transformer/Slice_3_output_0")[0]
        self.small("prop.anchor_center", center)
        self.small("prop.anchor_size", size)
        self.small("query.ref_offset", self.model.get("_v_3487")[0])
        self.small("query.ref_scale", self.model.get("/transformer/Exp_1_output_0")[0])
        self.small("query.content", self.model.get("/transformer/Tile_1_output_0")[0])

    def decoder(self, layers: int):
        # Sine embedding of the reference boxes. The sines and the cosines are interleaved in the export. They are
        # computed as two blocks by the engine, so the inputs of the subsequent linear layer are permuted accordingly.
        divisor = self.model.get("/transformer/decoder/Constant_7_output_0").astype(np.float32)
        scale = self.model.scalar("/transformer/decoder/Mul")
        self.small("dec.sin_freq", scale / divisor[0::2])
        self.small("dec.cos_freq", scale / divisor[1::2])
        bias, weight = self.model.linear(f"{DECODER}ref_point_head.layers.0")
        # The export concatenates the embeddings as (y, x, w, h), the engine computes them as (x, y, w, h)
        weight = weight.reshape(weight.shape[0], 4, -1, 2)[:, [1, 0, 2, 3]].transpose(0, 3, 1, 2)
        self.matrix("dec.ref.0.weight", weight.reshape(weight.shape[0], -1))
        self.small("dec.ref.0.bias", bias)
        self.linear("dec.ref.1", f"{DECODER}ref_point_head.layers.1")

        for i in range(layers):
            src, dst = f"{DECODER}layers.{i}.", f"dec.{i}."
            nodes = f"/transformer/decoder/layers.{i}/self_attn/"
            for name, node in (("q", "Add"), ("k", "Add_1"), ("v", "Add_2")):
                if i == 0 and name == "v":
                    # The first layer attends to the constant query content, so its values are constant as well
                    values = self.model.get(f"{nodes}Reshape_5_output_0")[0]  # [heads, queries, head_dim]
                    self.matrix(f"{dst}self.v", values)
                    continue
                bias, weight = self.model.bias_and_weight(self.model.nodes[nodes + node])
                self.matrix(f"{dst}self.{name}.weight", weight)
                self.small(f"{dst}self.{name}.bias", bias)
            self.matrix(f"{dst}self.out.weight", self.model.get(f"{src}self_attn.out_proj.weight"))
            self.small(f"{dst}self.out.bias", self.model.get(f"{src}self_attn.out_proj.bias"))
            for j in range(3):
                self.norm(f"{dst}norm{j + 1}", f"{src}norm{j + 1}")
            self.linear(f"{dst}cross.offsets", f"{src}cross_attn.sampling_offsets")
            self.linear(f"{dst}cross.weights", f"{src}cross_attn.attention_weights")
            self.linear(f"{dst}cross.v", f"{src}cross_attn.value_proj")
            self.linear(f"{dst}cross.out", f"{src}cross_attn.output_proj")
            self.linear(f"{dst}fc1", f"{src}linear1")
            self.linear(f"{dst}fc2", f"{src}linear2")
        self.norm("dec.norm", f"{DECODER}norm")
        self.linear("head.class", "class_embed")
        for i in range(3):
            self.linear(f"head.box.{i}", f"bbox_embed.layers.{i}")

    def line_head(self, blocks: int):
        for i in range(blocks):
            src, dst = f"line_segmentation_head.blocks.{i}.", f"line.{i}."
            self.matrix(f"{dst}dw.weight", self.model.get(f"{src}dwconv.weight"))
            self.small(f"{dst}dw.bias", self.model.get(f"{src}dwconv.bias"))
            self.norm(f"{dst}norm", f"{src}norm")
            self.linear(f"{dst}pw", f"{src}pwconv1")
        self.matrix("line.out.weight", self.model.get("line_segmentation_head.out_conv.weight").reshape(1, -1))
        self.small("line.out.bias", self.model.get("line_segmentation_head.out_conv.bias"))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("model_dir", type=Path, help="Directory with onnx/rfdetr.onnx and model_config.yaml")
    parser.add_argument("output", type=Path, help="Path of the resulting GGUF file")
    args = parser.parse_args()

    model = OnnxModel(args.model_dir / "onnx" / "rfdetr.onnx")
    classes = yaml.safe_load((args.model_dir / "model_config.yaml").read_text())["detection"]["classes"]

    patch_weight = model.get(f"{ENCODER}embeddings.patch_embeddings.projection.weight")
    dim, channels, patch, _ = patch_weight.shape
    if model.input_shape != [1, channels, model.input_shape[2], model.input_shape[2]]:
        raise ValueError(f"Expected a static, square input, got {model.input_shape}")
    encoder_layers = sum(f"{ENCODER}encoder.layer.{i}.norm1.weight" in model.initializers for i in range(100))
    decoder_layers = sum(f"{DECODER}layers.{i}.norm1.weight" in model.initializers for i in range(100))
    projector_blocks = sum(f"{PROJECTOR}0.m.{i}.cv1.conv.weight" in model.initializers for i in range(100))
    line_blocks = sum(f"line_segmentation_head.blocks.{i}.dwconv.weight" in model.initializers for i in range(100))
    windows = 2
    # Layers in which the tokens of all windows attend to each other
    layer_nodes = "/backbone/backbone.0/encoder/encoder/encoder/layer."
    global_layers = [i for i in range(encoder_layers) if f"{layer_nodes}{i}/Reshape" in model.nodes]
    # Layers whose output is used by the projector
    feature_layers = [
        int(node.input[0].split("layer.")[1].split("/")[0]) for node in model.consumers[f"{ENCODER}layernorm.weight"]
    ]
    encoder_attention = model.nodes[f"{layer_nodes}0/attention/attention/Reshape"]
    encoder_heads = int(model.get(encoder_attention.input[1])[2])
    values = model.get("/transformer/decoder/layers.0/self_attn/Reshape_5_output_0")
    sampling = model.get(model.nodes["/transformer/decoder/layers.0/cross_attn/Reshape"].input[1])
    if len(classes) != model.get("class_embed.bias").size:
        raise ValueError(f"The model_config.yaml lists {len(classes)} classes, which does not match the model")

    writer = gguf.GGUFWriter(str(args.output), ARCH)
    writer.add_name(args.model_dir.name)
    writer.add_uint32(f"{ARCH}.format_version", FORMAT_VERSION)
    writer.add_array(f"{ARCH}.classes", classes)
    for key, value in {
        "image_size": model.input_shape[2],
        "patch_size": patch,
        "window_count": windows,  # Per axis
        "encoder.layers": encoder_layers,
        "encoder.heads": encoder_heads,
        "projector.blocks": projector_blocks,
        "decoder.layers": decoder_layers,
        "decoder.self_heads": values.shape[1],
        "decoder.cross_heads": sampling[2],
        "decoder.cross_points": sampling[4],
        "line.blocks": line_blocks,
        "line.upscale": 4,
    }.items():
        writer.add_uint32(f"{ARCH}.{key}", int(value))
    writer.add_array(f"{ARCH}.encoder.global_layers", global_layers)
    writer.add_array(f"{ARCH}.encoder.feature_layers", feature_layers)
    # Constants of the graph are taken over as they are, because an export in reduced precision rounds them as well
    encoder_scale = model.scalar(f"{layer_nodes}0/attention/attention/Mul")
    decoder_scale = model.scalar("/transformer/decoder/layers.0/self_attn/Mul_1")
    writer.add_float32(f"{ARCH}.encoder.attention_scale", encoder_scale**2)
    writer.add_float32(f"{ARCH}.decoder.attention_scale", decoder_scale**2)
    writer.add_float32(f"{ARCH}.encoder.norm_eps", model.epsilon(f"{ENCODER}encoder.layer.0.norm1.weight"))
    writer.add_float32(f"{ARCH}.decoder.norm_eps", model.epsilon(f"{DECODER}layers.0.norm1.weight"))

    converter = Converter(model, writer)
    converter.embeddings(model.input_shape[2], patch, windows, dim)
    converter.encoder(encoder_layers)
    converter.projector(projector_blocks)
    converter.proposals()
    converter.decoder(decoder_layers)
    converter.line_head(line_blocks)

    writer.write_header_to_file()
    writer.write_kv_data_to_file()
    writer.write_tensors_to_file()
    writer.close()
    print(f"Wrote {args.output} ({args.output.stat().st_size / 2**20:.1f} MiB)")


if __name__ == "__main__":
    main()
