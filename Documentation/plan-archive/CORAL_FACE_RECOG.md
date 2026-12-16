# Coral face recognition and model co-compiling (the two CORAL_PLAN.md follow-ups)

Status (2026-10-16): **COMPLETE.** Face recognition runs on the Coral whenever faces are found on it. The
co-compile was tried and **not adopted**. Both items came from `Documentation/TODO.md`, and the first Coral work is in
`Documentation/plan-archive/CORAL_PLAN.md`. Regression tests are in `test/test_coral.py` (`FaceRecognitionTest`,
`FaceEmbedderTest`, `FaceAlignmentTest`). No robot1 venv or apt changes were needed: ai-edge-litert, dlib and
dlib's 5-point landmark model were already installed.

## 1. Face recognition on the Coral

### What runs

`vision/facedetect.py`, when the face finder is on the Coral and `FACE_RECOG_ACCEL` is `AUTO` (the default):

1. **Landmarks.** The Coral face box is mapped to a dlib-HOG-sized box (`landmark_box`). dlib's 5-point model then
   finds the eye corners.
2. **Alignment.** A similarity transform puts the two eye centers on the ArcFace 112x112 template (`align_face`).
3. **Embedding.** `models/mobilefacenet_w600k_int8_edgetpu.tflite` runs on the Coral and gives a 512-D vector.
4. **Matching.** The vector is compared with `face_embeddings.pickle` by cosine distance. Every enrolled
   embedding within `FACE_RECOG_MAX_DIST` (0.60) votes for its person, and the most votes wins. No votes means
   "Unknown".

Faces cut off by the frame edge stay "Unknown" without being recognized, as before. dlib with
`encodings.pickle` is still the fallback in these cases:
- the face finder is on HOG;
- `FACE_RECOG_ACCEL=CPU` (env var or `config_local.py`);
- `face_embeddings.pickle` is missing;
- a Coral call raises (it then stays on dlib).

At startup the vision process logs `face recognizer: backend=<coral|dlib> (<reason>)`. Debug-level
`face recognizer: <name>, closest person_b=0.512 ...` lines show each face's closest distance per person.

### Enrollment

`tools/train_model.py` (with **robot.service stopped**, since it needs the Coral) builds both files from
`$ROBO_FACE_DATA_DIR`:
- `encodings.pickle`, for dlib, as before;
- `face_embeddings.pickle`.

Enrollment finds faces with the Coral face model, not HOG, because alignment depends on the box. Each face is
stored four times: sharp, and as it looks 64, 48 and 36 px wide (`ENROLL_LOWRES_PX`). Without the Coral it
prints a warning and rebuilds only `encodings.pickle`.

### Model

- **Source:** InsightFace `w600k_mbf.onnx` (MobileFaceNet, ArcFace loss, trained on WebFace600K), from the
  `buffalo_s` pack (github.com/deepinsight/insightface, release v0.7).
- **License:** InsightFace releases its pretrained weights for non-commercial research use only. That suits this
  private hobby robot, but keep it in mind before any other use.
- **Size:** 4.1 MB compiled. All 169 ops map to the Edge TPU, with 3.56 MiB cached on chip.

Built on an x86 box (not reproducible on a Pi):
1. Make a venv with tensorflow-cpu 2.17, tf_keras 2.17, onnx 1.16.2, onnx2tf 1.26.3, onnx_graphsurgeon,
   sng4onnx and `numpy<2`.
2. Convert with `onnx2tf`, using `batch_size=1`, `output_signaturedefs=True` and
   **`disable_group_convolution=True`**. Without that last flag, one depthwise conv comes out as a grouped
   `CONV_2D` v6, which no Edge TPU compiler can parse.
   - onnx2tf downloads sample images during conversion, and the download now fails.
   - Monkeypatch `onnx2tf.onnx2tf.download_test_image_data` and `onnx2tf.utils.common_functions.download_test_image_data`
     to return the calibration array instead.
3. Quantize with `TFLiteConverter.from_saved_model`, full-integer `TFLITE_BUILTINS_INT8`.
   - Input is uint8 RGB (scale 1/127.5, zero point 127, so raw pixels go straight in). Output is int8.
   - The representative data is the 57 aligned training crops plus their mirror images, scaled to
     (x - 127.5) / 127.5.
4. Compile with `edgetpu_compiler` 16.0.
   - Google's Coral apt repo now returns 403. The same binary is in the `ultralytics/assets` GitHub release
     `v0.0.0`, as `edgetpu-compiler_16.0_amd64.tar.gz`; it runs from its own bundled loader with no install.
   - Compiler 14.1 (in the `google-coral/edgetpu` repo, `compiler/x86_64`) rejects this model's `TRANSPOSE` and
     crashes on it.

### Measurements (robot1, 2026-10-16)

- **Speed:** 7.6 ms per face on the Coral vs 535 ms for dlib. In security mode, switching from the face finder
  costs a weight reload, about 21 ms per face. With no faces in view the recognizer never runs.
  - An A/B in security mode (sandbox, no faces) showed no slowdown: face 174 vs 227 ms, person 48 vs 72 ms.
    In-service numbers swing ±25% with roaming load.
- **Training photos, leave-one-out** (57 faces, 4 people):
  - Coral int8: 57/57, equal-error rate 0.4%.
  - Float model: 57/57, 0.4%.
  - dlib: 57/57, 1.5%.
  - The closest pair of *different* people was 0.596.
- **Training photos through the real pipeline** (Coral face boxes): Coral 0 wrong names; dlib 4 wrong
  (person_b->person_d x2, person_a->person_b, person_c->person_b).
- **Unseen photos** (`facial_recognition/dataset/test`, 5 of person_a, side-on, glasses): Coral "person_a" 4/4 (one photo
  has no face found). dlib: person_a 3, person_b 1.
- **Live, a printed group test photo held up to the camera** (faces ~50 px), 32 faces labelled by their place
  in the print:

  | | Closest person correct | Named right | Unknown | Named wrong |
  |---|---|---|---|---|
  | Coral, first enrollment, 0.55 | 28/32 | 9 | 23 | 0 |
  | Coral, low-res enrollment, 0.60 (shipped) | | 11 | 21 | 0 |
  | dlib | 22/32 | 22 | 0 | 10 (person_d called "person_c" every time) |

  - Loosening the cutoff to name these small faces does not work. At 0.75-0.80 the Coral named a face whose own
    person was removed from enrollment ("a stranger") in 16-28% of cases.
  - With low-res enrollment at 0.60, no stranger was named.
  - Security mode alerts on every face whatever its name, so a wrong name mislabels an alert. It doesn't
    suppress one.

### Problems found on the way

- **Box mismatch.** The Coral face box is ~1.75x wider than dlib HOG's (forehead and hair). Fed to dlib's
  landmark model, it put the eyes elsewhere for 16 of 54 photos (self-distance 0.4-0.9).
  - Mapping it (`landmark_box`, fitted on those photos: width x0.571, center +3.9% down) left 5: profiles, tiny
    blurred faces, and a frame-edge face.
  - Enrolling from the same Coral boxes as runtime fixed the rest.
- **Alignment.** Eye-only alignment (dlib 5-point, ~7 ms) matched or beat 5-point alignment from dlib's 68-point
  model (EER 0.4% vs 0.9%).

### If enrolled people stay "Unknown" in person

The enrollment photos are close-ups (faces 130-190 px). The likely next step is to re-shoot enrollment photos from
the robot's own camera at the distances it sees people (`tools/headshots.py`), re-run `tools/train_model.py`, and
check the debug distances. Don't loosen `FACE_RECOG_MAX_DIST` without re-running the stranger check above.

## 2. Co-compiling the Coral models: tried, not adopted

Security mode alternates the face finder (10 invokes per check: full frame + 3x3 tiles) and the person
detector, and each switch re-sends weights. Compiling models together makes them share the 8 MB on-chip memory.
Measured on robot1 with the service stopped, medians per security frame (face check + person):

| Build | Person alone | Face check alone | Security frame |
|---|---|---|---|
| Separate (current) | 16.6 ms | 110 ms | 170 ms |
| Co-compiled, compiler 14.1, face first | 37.7 ms | 108 ms | **146 ms** |
| Co-compiled, compiler 14.1, person first | 17.2 ms | 255 ms | 271 ms |
| Co-compiled, compiler 16.0, face first | 27.0 ms | 185 ms | 209 ms |
| Face + recognizer + person, compiler 16.0 (any order) | 26-27 ms | 193-206 ms | 222-232 ms (+13 ms recognizer) |

- Compiler 14.1 gives all the cache to the first model listed and streams the rest. Compiler 16.0 splits the
  cache across the models, so every model streams part of its weights on every invoke. That is worse here,
  because the face finder runs 10 times per check.
- The one win (14.1, face first, -24 ms per security frame) more than doubles the person detector's time when it
  runs alone (16.6 -> 37.7 ms, halloween/`MODE_PERSON`). In-service security timing swings more than 24 ms. 14.1
  also can't compile the recognizer (above).
- Detections were identical in every build.
