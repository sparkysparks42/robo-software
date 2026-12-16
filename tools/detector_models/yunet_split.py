# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""YuNet ONNX -> outputs taken before each head's Transpose/Reshape (NCHW conv/sigmoid maps).

The released graph flattens each head with Reshape constants for a 640x640 input; without that tail the
convolutional graph takes any input that is a multiple of 32, fixed here (the Edge TPU needs static shapes).
Usage: yunet_split.py in.onnx out.onnx H W
"""
import sys

import onnx
from onnx import helper

src, dst, H, W = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
m = onnx.load(src)
g = m.graph
prod = {o: n for n in g.node for o in n.output}
outs = []
for o in list(g.output):
    t, sigmoid = o.name, False
    while prod[t].op_type in ("Reshape", "Transpose", "Flatten", "Sigmoid"):
        sigmoid |= prod[t].op_type == "Sigmoid"
        t = prod[t].input[0]
    # cls/obj apply their Sigmoid after flattening: put it back on the map (int8 wants 0..1, not logits).
    g.node.append(helper.make_node("Sigmoid" if sigmoid else "Identity", [t], [o.name + "_map"]))
    outs.append(helper.make_tensor_value_info(o.name + "_map", onnx.TensorProto.FLOAT,
                                              [1, 4 if "bbox" in o.name else 10 if "kps" in o.name else 1, 0, 0]))
del g.output[:]
g.output.extend(outs)
live = {o.name for o in g.output}
keep = []
for n in reversed(list(g.node)):
    if any(x in live for x in n.output):
        keep.append(n)
        live.update(n.input)
del g.node[:]
g.node.extend(reversed(keep))
inits = [t for t in g.initializer if t.name in live]
del g.initializer[:]
g.initializer.extend(inits)
g.input[0].type.tensor_type.shape.dim[2].dim_value = H
g.input[0].type.tensor_type.shape.dim[3].dim_value = W
for i, o in enumerate(g.output):  # every head: C x H/stride x W/stride
    stride = (8, 16, 32)[i % 3]
    for dim, v in zip(o.type.tensor_type.shape.dim[2:], (H // stride, W // stride)):
        dim.dim_value = v
onnx.checker.check_model(m)
onnx.save(m, dst)
print(dst, [o.name for o in g.output])
