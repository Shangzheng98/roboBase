"""Build a tiny constant-output ONNX test fixture, never a trained model."""

import argparse
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper


def make_fixture(path, kind):
    # An 80 x 40 source maps to y = 16..48 in a 64 x 64 letterbox.
    rows = np.array([
        [8, 20, 56, 44, 0.90, 1],   # (10, 5, 60, 30)
        [0, 0, 32, 32, 0.75, 2],    # clipped to (0, 0, 40, 20)
        [0, 0, 64, 8, 0.95, 1],     # padding only
        [8, 20, 24, 32, 0.10, 1],   # low score
        [0, 0, 0, 0, 0, 0],         # unused row
    ], dtype=np.float32)
    if kind == "keypoints":
        rows = np.pad(rows, ((0, 0), (0, 3)))
    elif kind == "raw":
        rows[0, 5] = 0.42  # probability where an integer class is required
    elif kind == "invalid":
        rows[0, 0] = np.nan
    elif kind == "shape":
        rows = rows[:, :5]

    # Keep the output connected to the input so OpenCV imports a real graph.
    weights = np.zeros((rows.size, 3, 1, 1), dtype=np.float32)
    shape = np.array((1, *rows.shape), dtype=np.int64)
    graph = helper.make_graph([
        helper.make_node("GlobalAveragePool", ["image"], ["pooled"]),
        helper.make_node("Conv", ["pooled", "weights", "bias"], ["flat"], kernel_shape=[1, 1]),
        helper.make_node("Reshape", ["flat", "shape"], ["rows"]),
    ], "fixture",
        [helper.make_tensor_value_info("image", TensorProto.FLOAT, [1, 3, 64, 64])],
        [helper.make_tensor_value_info("rows", TensorProto.FLOAT, [1, *rows.shape])],
        [numpy_helper.from_array(weights, "weights"),
         numpy_helper.from_array(rows.flatten(), "bias"),
         numpy_helper.from_array(shape, "shape")])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 13)], ir_version=8)
    onnx.checker.check_model(model)
    onnx.save(model, str(path))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--kind", choices=["boxes", "keypoints", "raw", "invalid", "shape"], default="boxes")
    args = parser.parse_args()
    make_fixture(args.output, args.kind)
