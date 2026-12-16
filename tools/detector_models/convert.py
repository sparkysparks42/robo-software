# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""onnx -> full-int8 TFLite (per-tensor, uint8 in / int8 out) with onnx2tf, calibrated on calib.npy.

onnx2tf downloads sample images for its accuracy check (that URL now 403s): hand it the calibration set.
Usage: convert.py model.onnx out_dir calib.npy input_name [N,C,H,W]  (fixes a dynamic input shape)
"""
import os
import sys

import numpy as np
import onnx2tf
from onnx2tf.utils import common_functions

model, out_dir, calib, input_name = sys.argv[1:5]
shape = [f"{input_name}:{sys.argv[5]}"] if len(sys.argv) > 5 else None
data = np.load(calib)
onnx2tf.onnx2tf.download_test_image_data = lambda: data
common_functions.download_test_image_data = lambda: data
onnx2tf.convert(
    input_onnx_file_path=model,
    output_folder_path=out_dir,
    output_integer_quantized_tflite=True,
    quant_type=os.environ.get("QUANT_TYPE", "per-tensor"),
    custom_input_op_name_np_data_path=[[input_name, calib, [[[[0.0, 0.0, 0.0]]]], [[[[1.0, 1.0, 1.0]]]]]],
    input_quant_dtype="uint8",
    output_quant_dtype="int8",
    batch_size=1,
    output_signaturedefs=True,
    not_use_onnxsim=True,
    disable_group_convolution=True,
    overwrite_input_shape=shape,
    non_verbose=True,
)
