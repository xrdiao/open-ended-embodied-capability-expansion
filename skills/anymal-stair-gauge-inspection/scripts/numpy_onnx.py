"""Strict CPU fallback for float32 ONNX graphs composed of Gemm and Elu."""
from pathlib import Path
import struct
from types import SimpleNamespace

import numpy as np


def varint(data, cursor):
    value = 0
    for shift in range(0, 70, 7):
        byte = data[cursor]
        cursor += 1
        value |= (byte & 127) << shift
        if byte < 128:
            return value, cursor
    raise ValueError("Invalid protobuf varint")


def fields(data):
    result = {}
    cursor = 0
    while cursor < len(data):
        tag, cursor = varint(data, cursor)
        field, wire = tag >> 3, tag & 7
        if wire == 0:
            value, cursor = varint(data, cursor)
        elif wire in (1, 2, 5):
            if wire == 2:
                size, cursor = varint(data, cursor)
            else:
                size = 8 if wire == 1 else 4
            value = data[cursor:cursor + size]
            if len(value) != size:
                raise ValueError("Truncated protobuf field")
            cursor += size
        else:
            raise ValueError(f"Unsupported protobuf wire type {wire}")
        result.setdefault(field, []).append(value)
    return result


def one(message, field, default=None):
    values = message.get(field, [])
    if len(values) > 1:
        raise ValueError(f"Expected one value for protobuf field {field}")
    return values[0] if values else default


def value_info(raw):
    info = fields(raw)
    tensor = fields(one(fields(one(info, 2)), 1))
    if one(tensor, 1) != 1:
        raise ValueError("Only float32 tensor I/O is supported")
    shape = [one(fields(d), 1) for d in fields(one(tensor, 2)).get(1, [])]
    if not all(isinstance(d, int) and d > 0 for d in shape):
        raise ValueError("Only static positive dimensions are supported")
    return SimpleNamespace(name=one(info, 1).decode(), shape=shape)


def tensor_value(raw, graph_path):
    tensor = fields(raw)
    if one(tensor, 2) != 1:
        raise ValueError("Only float32 initializers are supported")
    shape = []
    for value in tensor.get(1, []):
        if isinstance(value, int):
            shape.append(value)
        else:
            cursor = 0
            while cursor < len(value):
                dim, cursor = varint(value, cursor)
                shape.append(dim)
    if one(tensor, 14, 0) == 1:
        entries = [fields(entry) for entry in tensor.get(13, [])]
        metadata = {one(entry, 1).decode(): one(entry, 2).decode() for entry in entries}
        location = Path(metadata["location"])
        if len(location.parts) != 1 or location.name != graph_path.name + ".data":
            raise ValueError("Unexpected external tensor file")
        offset = int(metadata.get("offset", 0))
        length = int(metadata["length"])
        with (graph_path.parent / location).open("rb") as stream:
            stream.seek(offset)
            data = stream.read(length)
    else:
        data = one(tensor, 9)
    if len(data) != int(np.prod(shape)) * 4:
        raise ValueError("Wrong initializer byte count")
    value = np.frombuffer(data, dtype="<f4").reshape(shape)
    if not np.all(np.isfinite(value)):
        raise ValueError("Non-finite initializer")
    return one(tensor, 8).decode(), value


def attribute(raw):
    message = fields(raw)
    name = one(message, 1).decode()
    if 2 in message:
        return name, struct.unpack("<f", one(message, 2))[0]
    if 3 in message:
        return name, one(message, 3)
    raise ValueError(f"Unsupported attribute {name}")


class SessionOptions:
    intra_op_num_threads = 1
    inter_op_num_threads = 1


class InferenceSession:
    def __init__(self, graph, sess_options=None, providers=None):
        if providers != ["CPUExecutionProvider"]:
            raise ValueError("This fallback supports the CPU provider only")
        path = Path(graph)
        graph = fields(one(fields(path.read_bytes()), 7))
        self.inputs = [value_info(v) for v in graph[11]]
        self.outputs = [value_info(v) for v in graph[12]]
        self.weights = dict(tensor_value(v, path) for v in graph[5])
        self.nodes = []
        for raw in graph[1]:
            node = fields(raw)
            op = one(node, 4).decode()
            inputs = [v.decode() for v in node[1]]
            output = one(node, 2).decode()
            attrs = dict(attribute(v) for v in node.get(5, []))
            allowed = {"Gemm": {"alpha", "beta", "transA", "transB"}, "Elu": {"alpha"}}
            if op not in allowed or attrs.keys() - allowed[op] or one(node, 7, b"") not in (b"", b"ai.onnx"):
                raise ValueError(f"Unsupported node {op} {attrs}")
            self.nodes.append((op, inputs, output, attrs))

    def get_inputs(self):
        return self.inputs

    def get_outputs(self):
        return self.outputs

    def run(self, outputs, feed):
        values = {**self.weights, **feed}
        for item in self.inputs:
            if list(values[item.name].shape) != item.shape:
                raise ValueError(f"Unexpected shape of {item.name}")
        for op, inputs, output, attrs in self.nodes:
            if op == "Gemm":
                a, b, bias = (values[name] for name in inputs)
                if attrs.get("transA", 0):
                    a = a.T
                if attrs.get("transB", 0):
                    b = b.T
                values[output] = attrs.get("alpha", 1.) * (a @ b) + attrs.get("beta", 1.) * bias
            else:
                x = values[inputs[0]]
                values[output] = np.maximum(x, 0.) + attrs.get("alpha", 1.) * np.expm1(np.minimum(x, 0.))
        return [values[name] for name in outputs]
