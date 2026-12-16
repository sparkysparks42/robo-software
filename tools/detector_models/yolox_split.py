# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""YOLOX ONNX (decode_in_inference=False) -> per-level outputs reg{i} [1,4,h,w], obj{i} [1,1,h,w], cls{i} [1,80,h,w].

The released graph concatenates each level's raw box regression (unbounded), objectness and class scores
(0..1) into one tensor; int8 would give them one scale. Output the three heads of each level separately and
decode on the host (grid offsets, exp(wh) * stride).
Usage: yolox_split.py in.onnx out.onnx [H W]  (re-fix the input size; any multiple of 32)
"""
import sys

import onnx
from onnx import helper

src, dst = sys.argv[1:3]
resize = (int(sys.argv[3]), int(sys.argv[4])) if len(sys.argv) > 4 else None
m = onnx.shape_inference.infer_shapes(onnx.load(src))
g = m.graph
shapes = {v.name: [d.dim_value for d in v.type.tensor_type.shape.dim] for v in g.value_info}
level_concats = [n for n in g.node if n.op_type == "Concat" and len(n.input) == 3
                 and any(c.input == list(n.output) or n.output[0] in c.input for c in g.node if c.op_type == "Reshape")]
assert len(level_concats) == 3, [n.name for n in level_concats]
outs = []
for i, c in enumerate(level_concats):
    for name, tensor in zip(("reg", "obj", "cls"), c.input):
        g.node.append(helper.make_node("Identity", [tensor], [f"{name}{i}"]))
        outs.append(helper.make_tensor_value_info(f"{name}{i}", onnx.TensorProto.FLOAT, shapes[tensor]))
del g.output[:]
g.output.extend(outs)
# Drop the now-unused flatten/concat tail (and anything else dead).
live = {o.name for o in g.output}
keep = []
for n in reversed(list(g.node)):
    if any(o in live for o in n.output):
        keep.append(n)
        live.update(n.input)
del g.node[:]
g.node.extend(reversed(keep))
inits = [t for t in g.initializer if t.name in live]
del g.initializer[:]
g.initializer.extend(inits)
if resize:
    dims = g.input[0].type.tensor_type.shape.dim
    dims[2].dim_value, dims[3].dim_value = resize
    for o in g.output:
        del o.type.tensor_type.shape.dim[:]
    del g.value_info[:]
    m = onnx.shape_inference.infer_shapes(m)
onnx.checker.check_model(m)
onnx.save(m, dst)
print(dst, [(o.name, shapes[o.name] if o.name in shapes else None) for o in g.output][:3])
