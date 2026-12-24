# Building the YOLOX and YuNet detector models

How `models/yolox_tiny_256x416_int8*.tflite` and `models/yunet_416x640_int8_edgetpu.tflite` are made from the
upstream ONNX releases. Runs on an x86-64 Linux host (the Edge TPU compiler is x86-64 only), not on the robot.
Source checksums are in [model-manifest.json](../../LICENSES/model-manifest.json).

## Why the heads are split

Both released graphs end by concatenating each level's box regression (unbounded values) with its scores
(0..1) into one output. Full-integer quantization gives that tensor one scale, so every score lands on 0 or one
step of ~1.7. The split scripts drop that tail and output the maps directly; `vision/grid_decode.py` decodes them
on the host. YOLOX-Tiny at 416x416 does not compile ("large activation tensors"); at 256x416 every op runs on the
Edge TPU, as does YuNet at 416x640.

## Environment

- Python venv: `tensorflow-cpu==2.17.*`, `tf_keras==2.17.*`, `onnx==1.16.2`, `onnx2tf==1.26.3`,
  `onnx_graphsurgeon`, `sng4onnx`, `onnxruntime`, `opencv-python-headless`, `numpy<2`.
- Edge TPU compiler 16.0: `edgetpu-compiler_16.0_amd64.tar.gz` from the ultralytics/assets release `v0.0.0`
  (Google's apt repository is gone; compiler 14.1 does not handle these graphs).
- Calibration images: COCO128 (`coco128.zip`, same release), `images/` only.

## Steps

```bash
# YOLOX-Tiny (Apache-2.0): BGR 0..255, top-left letterbox
curl -LO https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx
python yolox_split.py yolox_tiny.onnx yolox_tiny_256x416.onnx 256 416
python make_calib.py 256 416 calib_256x416.npy --bgr --raw255 --topleft coco128/images
python convert.py yolox_tiny_256x416.onnx yolox_tf calib_256x416.npy images
cp yolox_tf/yolox_tiny_256x416_full_integer_quant.tflite yolox_tiny_256x416_int8.tflite

# YuNet (MIT): BGR 0..255, the 640x400 detector image padded to 416x640
curl -LO https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx
python yunet_split.py face_detection_yunet_2023mar.onnx yunet_416x640.onnx 416 640
python make_calib.py 416 640 calib_416x640.npy --bgr --raw255 --topleft coco128/images
python convert.py yunet_416x640.onnx yunet_tf calib_416x640.npy input
cp yunet_tf/yunet_416x640_full_integer_quant.tflite yunet_416x640_int8.tflite

# Both in one call (see below)   # -> yunet_416x640_int8_edgetpu.tflite, yolox_tiny_256x416_int8_edgetpu.tflite
edgetpu_compiler -s yunet_416x640_int8.tflite yolox_tiny_256x416_int8.tflite
```

## Why the two are compiled together

The compiler stamps each output with a random parameter-caching token. The Coral keeps the cached weights of
one token at a time, so two separately compiled models reload their weights over USB every time the vision
process switches between them, and that reload, once per frame, hung the Coral every few hours. Compiled in one
call, the models share one token and split the on-chip cache, and whatever does not fit is streamed with every
run instead. The compiler's summary shows the split ("On-chip memory used for caching model parameters" and
"Off-chip memory used for streaming uncached model parameters"). Recompile both whenever either changes: a
model compiled alone, or in a different call, gets a new token.

`convert.py` quantizes per tensor with a uint8 input (scale 1, so raw pixel values go straight in) and int8
outputs. onnx2tf downloads sample images for its accuracy check from a URL that now returns 403; the script
hands it the calibration set instead. onnx2tf needs several GB of RAM per model.

Check a converted model against its float32 build before compiling: the int8 top score per image should stay
within a few hundredths of float32 (YOLOX-Tiny and YuNet do; YOLOX-Nano does not, and is not used).
