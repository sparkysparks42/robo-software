# Licenses and third-party notices

Original software and project documentation in **robo-software** are licensed under the
[MIT license](LICENSE), copyright (c) 2026 mike costa <mike@mike-costa.com>, except where a file
or the table below identifies separate terms. Retain the applicable copyright and license notices
when redistributing software. Project source headers use SPDX identifiers; they do not replace
third-party grants or notices.

The original WAV sound clips are **CC BY 4.0**; see [sounds/LICENSE.md](sounds/LICENSE.md) and the
[full license](LICENSES/CC-BY-4.0.txt). Mechanical and electrical CAD and manufacturing files are
maintained separately in **robo-hardware** under CC BY 4.0. Its BOM-generation helper is MIT.

## Bundled third-party material

| Material | Copyright / source | Terms and modifications |
|---|---|---|
| `drivers/qwiic_icm20948.py` | SparkFun Electronics, 2020; [upstream](https://github.com/sparkfun/Qwiic_ICM20948_Py) | [MIT](LICENSES/MIT-SparkFun.txt); adapted for robot initialization and acquisition; original notice retained |
| `drivers/icm20948_dmp.py`, `drivers/icm20948_dmp_firmware.py` | SparkFun Electronics, 2016, 2020; [ICM-20948 Arduino library](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary), [license](https://github.com/sparkfun/SparkFun_ICM-20948_ArduinoLibrary/blob/main/License.md) | [MIT](LICENSES/MIT-SparkFun.txt); Python port of DMP loading/configuration and bundled firmware data |
| `drivers/vl53l4cd.py` | Adafruit Industries, Scott Shawcroft and Carter Nelson; [upstream](https://github.com/adafruit/Adafruit_CircuitPython_VL53L4CD) | [Unlicense](LICENSES/Unlicense.txt), as identified in this bundled version; adapted initialization, timing and error handling |
| `robosense/third_party/tomlplusplus/` | Mark Gillard; [upstream](https://github.com/marzer/tomlplusplus) | [MIT](LICENSES/MIT-tomlplusplus.txt); retained vendor license |
| `robosense/third_party/st_vl53l4cd/` | STMicroelectronics; [source/version record](robosense/third_party/st_vl53l4cd/SOURCE.md) | [BSD-3-Clause](LICENSES/BSD-3-Clause-ST.txt), open-source option of ST SLA0103; unmodified vendor driver; separate project platform layer, vendor notices retained |
| `robosense/third_party/st_vl53l5cx/` | STMicroelectronics; [source/version record](robosense/third_party/st_vl53l5cx/SOURCE.md) | [BSD-3-Clause](robosense/third_party/st_vl53l5cx/LICENSE.md); unmodified vendor driver; separate project platform layer, vendor notices retained |
| `robosense/drivers/pmw3901.cpp` (register tables) | Pimoroni Ltd, 2018; [upstream](https://github.com/pimoroni/pmw3901-python) | [MIT](LICENSES/MIT-Pimoroni.txt); PixArt's initialization register sequence ported to C++ |
| Three detector weights listed in [model-manifest.json](LICENSES/model-manifest.json) | Google / Google Coral; exact upstream Git blob matches recorded in manifest | [Apache 2.0](LICENSES/Apache-2.0.txt); unmodified model bytes |
| `models/yolox_tiny_256x416_int8*.tflite` | Megvii Inc., 2021-2022; [YOLOX](https://github.com/Megvii-BaseDetection/YOLOX) | [Apache 2.0](LICENSES/Apache-2.0.txt); converted from the released ONNX (head split per level, input fixed, int8, Edge TPU build), recorded in the manifest |
| `models/yunet_416x640_int8_edgetpu.tflite` | Shiqi Yu, 2020; [YuNet, OpenCV Zoo](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet) | [MIT](LICENSES/MIT-YuNet.txt); converted from the released ONNX (head maps kept, input fixed, int8, Edge TPU build), recorded in the manifest |

The DMP firmware bytes match SparkFun's `src/util/icm20948_img.dmp3a.h`
(Git blob `834203e8ef3c05f0090f0347984937021c617592`); the Python file wraps the unchanged
14,301-byte image. The upstream library's code/firmware MIT grant and its copyright notice are
retained in `LICENSES/MIT-SparkFun.txt` alongside the Qwiic driver's notice.

The model manifest records source URLs, SHA-256 checksums and upstream blob identifiers.
The source export checker rejects changed or additional weights until their review is recorded.

## Optional weights and installed dependencies

The 23 custom wake-word classifiers in `owwmodels/` are licensed under CC BY-NC-SA 4.0
(`LICENSES/CC-BY-NC-SA-4.0.txt`), not the project MIT grant, because their negative training data
includes the openWakeWord ACAV100M features by David Scripka, which are CC BY-NC-SA 4.0. Their
training sources are in [owwmodels/README.md](owwmodels/README.md) and the model manifest.

Public source exports omit the InsightFace-derived MobileFaceNet recognizer. Its upstream pretrained
weights have noncommercial research terms and redistribution of this converted artifact has not been
confirmed. It is not covered by the project MIT grant. See [models/README.md](models/README.md) for
behavior without it.

Python packages, OS libraries, downloaded speech voices, and openWakeWord feature extractors are
installed separately. Their upstream licenses continue to apply; installation instructions do not
grant additional rights. In particular, openWakeWord's Apache-2.0 code license does not clear every
classifier, training dataset or speech model used with it. Check each downloaded asset's terms.
