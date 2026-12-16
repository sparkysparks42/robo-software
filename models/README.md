# Perception models

The public source includes these unmodified Google detector weights under Apache 2.0:

- `mobilenet_ssd_v2_coco_quant_postprocess.tflite`: CPU person/object detector.
- `mobilenet_ssd_v2_coco_quant_postprocess_edgetpu.tflite`: Coral person/object detector.
- `ssd_mobilenet_v2_face_quant_postprocess_edgetpu.tflite`: Coral face detector.

Converted from upstream releases (recipe: [tools/detector_models](../tools/detector_models/README.md)):

- `yolox_tiny_256x416_int8.tflite`, `yolox_tiny_256x416_int8_edgetpu.tflite`: YOLOX-Tiny person/object
  detector, CPU and Coral (`PERSON_DETECT_MODEL = "yolox"`), Apache 2.0.
- `yunet_416x640_int8_edgetpu.tflite`: YuNet face detector on the Coral (`FACE_DETECT_MODEL = "yunet"`), MIT.

Sources, checksums and exact upstream Git blobs are in
[model-manifest.json](../LICENSES/model-manifest.json); the [Apache license](../LICENSES/Apache-2.0.txt)
and [third-party notices](../THIRD_PARTY_NOTICES.md) accompany the files.

## Optional face recognition

`mobilefacenet_w600k_int8_edgetpu.tflite` is an InsightFace-derived recognizer and is omitted from
public exports. InsightFace pretrained models have [noncommercial research terms](https://github.com/deepinsight/insightface/blob/master/model_zoo/README.md);
permission to redistribute this converted artifact has not been confirmed. Conversion to TFLite
or compilation for Coral does not establish an MIT grant.

Without this file, automatic face recognition falls back to the CPU/dlib path. Detection and
unenrolled `Unknown` labels remain available. Face enrollment is optional and stored privately;
see [FACE_ENROLLMENT.md](../Documentation/FACE_ENROLLMENT.md). Supply optional weights locally only
if you have the rights for your intended use. Existing private robot copies are retained.

Downloaded Piper speech models belong in `models/piper/` and retain the voice publisher's terms;
they are not bundled or licensed by this repository's MIT license.
