"""Express Kokoro's 1D interpolation and harmonic projection in Intel GPU supported shapes."""

import sys
from pathlib import Path

import numpy as np
import onnx
from onnx import helper, numpy_helper

release = Path(sys.argv[1])
model = onnx.load(release / "model.onnx")
weights = {value.name: value for value in model.graph.initializer}
axis = numpy_helper.from_array(np.array([2], dtype=np.int64), "gpu_resize_axis")
model.graph.initializer.append(axis)
nodes = []
for node in model.graph.node:
    if node.op_type == "Resize" and any(
        a.name == "mode" and a.s == b"linear" for a in node.attribute
    ):
        scales = numpy_helper.to_array(weights[node.input[2]])
        scales_4d = numpy_helper.from_array(
            np.insert(scales, 2, 1), node.name + "/scales4d"
        )
        model.graph.initializer.append(scales_4d)
        source, target = node.input[0], node.output[0]
        node.input[0] = node.name + "/in4d"
        node.input[2] = scales_4d.name
        node.output[0] = node.name + "/out4d"
        nodes.extend(
            [
                helper.make_node("Unsqueeze", [source, axis.name], [node.input[0]]),
                node,
                helper.make_node("Squeeze", [node.output[0], axis.name], [target]),
            ]
        )
    elif node.name == "/decoder/decoder/generator/m_source/l_linear/MatMul":
        # The GPU reports incompatible dimensions for this nine-harmonic dot product.
        weight = numpy_helper.from_array(
            numpy_helper.to_array(weights[node.input[1]]).reshape(9), "harmonic_weights"
        )
        model.graph.initializer.append(weight)
        product = node.name + "/weighted"
        nodes.extend(
            [
                helper.make_node("Mul", [node.input[0], weight.name], [product]),
                helper.make_node(
                    "ReduceSum", [product, axis.name], node.output, keepdims=1
                ),
            ]
        )
    else:
        nodes.append(node)
del model.graph.node[:]
model.graph.node.extend(nodes)
onnx.checker.check_model(model)
target = release / "model-gpu.onnx"
temp = target.with_suffix(".part")
onnx.save(model, temp)
temp.replace(target)
