# Computer vision summary

The person and face detectors: what was evaluated, what was picked and why, how the camera frame suits them,
timing, Coral vs CPU, and options for detecting other objects. The models are selected by `PERSON_DETECT_MODEL`
and `FACE_DETECT_MODEL` in `config.py`. How the models are built is in
[tools/detector_models/README.md](../tools/detector_models/README.md).

## 1. Models evaluated and picked

| Job | Original | Evaluated | Picked |
|---|---|---|---|
| Person | SSD MobileNet v2 (300x300) | YOLOX-Nano, YOLOX-Tiny (320x320, 256x416), YOLOv8n, YOLO11n | **YOLOX-Tiny 256x416** |
| Face finding | SSD face model, 13 calls per frame (whole frame + 4x3 tiles) | YuNet (one call on the whole frame) | **YuNet 416x640** |

Why these two:

- **License.** The repo is MIT. YOLOX is Apache-2.0 and YuNet is MIT. YOLOv8n and YOLO11n are AGPL-3.0, and
  SCRFD (InsightFace) is for noncommercial use only, so neither can be bundled. The YOLO models served only as
  comparison baselines; SCRFD was not tested.
- **Quantization.** YOLOX-Nano loses about half its detections in int8, so it was dropped. YOLOX-Tiny and YuNet
  stay within a few hundredths of float32.
- **Edge TPU fit.** YOLOX-Tiny at 416x416 does not compile ("large activation tensors"). At 256x416 every op runs
  on the Edge TPU, as does YuNet at 416x640.

### Person results

Measured on 103 robot2 frames: 73 with a person in them and 30 of furniture and clutter only.

| | SSD (bar 0.50) | YOLOX-Tiny (bar 0.70) |
|---|---|---|
| People found | 68/73 | **73/73** |
| Sitting on the couch | 2/5 | **5/5** |
| Far away, camera tilted down | 3/5 | **5/5** |
| Lowest score on a real person | 0.12 | **0.82** |
| Exercise bike called a person | 5/30 frames (scores 0.79–0.84) | 0/30 (highest 0.63 on the Coral) |

With YOLOX, people and look-alikes score in separate ranges, and the 0.70 bar sits in the gap. With the SSD the
ranges overlap, so no single bar removes the bike without losing people.

The Edge TPU build scores within 0.07 of the CPU int8 build, but it scored the bike 0.63 against 0.58 on the
CPU. Bars therefore need to be set from Coral scores. The 0.70 bar is under live trial on robot2.

No model detects people lying reclined on the couch.

### Face results

| | 13-tile SSD | YuNet |
|---|---|---|
| Close faces | 15/15 | 15/15 |
| Faces at 4 m (~25 px wide) | 1/5 | **5/5** |
| Faces at 6 m (~17 px wide) | 0/5 | 0/5 |
| Reclined on the couch | **3/3** | 1/3 |
| False faces | 0 | 0 |

**Recognition.** Recognition with YuNet matches the SSD path. The median distance to the enrolled embeddings is
0.503 with YuNet and 0.509 with the SSD; the match cutoff is 0.6. The YuNet face box is passed straight to the
dlib 5-point landmarks.

Aligning on YuNet's own eye points gave 0.551, which is too far from the enrolled embeddings, so every face came
out as "Unknown".

## 2. Camera frame resolution and size

The camera delivers 1280x800 grayscale (luma only). The pipeline removes the lens distortion at full size, then
downsamples to the 640x400 detector image.

| Model | What happens to the 640x400 image |
|---|---|
| SSD person / face | Squeezed into a 300x300 square: aspect distorted, detail lost |
| YOLOX-Tiny | Scaled by 0.64 to 410x256 and padded to 416x256: aspect kept |
| YuNet | Used at full size, padded to 416x640: nothing scaled |

The resolution suits the new models. Remaining limits:

- **Small faces.** A face at about 6 m is ~17 px wide at 640x400, and no model finds it. A YuNet build at
  1280x800 might reach farther; it is untested.
- **Grayscale.** The models are trained on color, and they were quantized with color calibration images. Scores
  are still high on gray frames. Recalibrating with gray robot frames is an option if needed.
- **Raw frame.** Detecting on the raw, still-distorted frame, which has a wider view, is untested. Raw frames are
  saved for that test.

## 3. Computation time

Measured on robot2 (Raspberry Pi 5 + Coral USB) on 640x400 frames. Times include image preparation and decoding.

| Model | Wall time | Host CPU time |
|---|---|---|
| SSD person | 12.9 ms | 5.7 ms |
| YOLOX-Tiny 256x416 | 23.4 ms | 9.9 ms |
| YOLOX-Tiny 320x320 | 21.0 ms | 5.1 ms |
| YOLOv8n 320 (baseline only) | 18.5 ms | 8.8 ms |
| YOLO11n 320 (baseline only) | 22.6 ms | 9.3 ms |
| SSD face, 13 tiles | 118.3 ms | 45.0 ms |
| YuNet 416x640 | 10.1 ms | 4.4 ms |
| **Person + face, original (SSD + 13-tile SSD)** | **~167 ms** | **~56 ms** |
| **Person + face, new (YOLOX + YuNet)** | **~50 ms** | **~18 ms** |

In the running service, the vision loop went from about 4.8 to 8.2 frames per second.

## 4. Coral or Pi 5 CPU

The Coral stays. Pi 5 CPU timings for YOLOX-Tiny and YuNet have not been measured yet.

What is known:

- The SSD person model takes about 74 ms on the Pi 5 CPU and about 11–13 ms on the Coral.
- The non-Coral face path, dlib HOG, takes about 560 ms.
- With the Coral, both new models together use about 18 ms of host CPU per frame.
- YOLOX-Tiny does more computation than the SSD, so on the CPU it is likely to be slower than 74 ms. That costs
  frame rate and CPU time needed by mapping and audio.

Against the Coral:

- It is discontinued, and the driver is a community build.
- Only one process at a time can use it.
- Unplugging it mid-run stops the vision process.

CPU paths:

- YOLOX has a CPU build, `models/yolox_tiny_256x416_int8.tflite`, selected with `PERSON_DETECT_ACCEL=CPU`.
- YuNet has no CPU build yet. Without a Coral, faces fall back to dlib HOG.

Timing both models on the Pi 5 CPU with the captured frames would settle the question with measurements.

## 5. Detecting other objects

YOLOX-Tiny is trained on COCO's 80 classes and scores all of them on every frame. Using more of them adds no
inference time. The household classes are grouped in `config.py` by what the map does with them:

| Group (`config.py`) | Classes | On the map |
|---|---|---|
| Anchors (`OBJECT_ANCHOR_LABELS`) | refrigerator, oven, toilet, bed, couch, dining table, potted plant, clock, sink, tv, microwave | Landmarks (`mapping/landmarks.py`): merged over sightings, saved with the map, drawn once seen 3 times, usable as coarse position cues |
| Temporary (`OBJECT_TEMPORARY_LABELS`) | chair, cat, bird, bicycle, suitcase, backpack, handbag, umbrella, teddy bear, sports ball, skateboard, baseball bat, baseball glove, tennis racket, frisbee | Session-only marks, the same rules as people (`mapping/person_marks.py`): cleared once the camera looks at the spot and they are gone |
| Seen only (`OBJECT_SEEN_LABELS`) | toaster, laptop, keyboard, mouse, remote, cell phone, book, vase, scissors, hair drier, toothbrush, tie, bottle, wine glass, cup, bowl, fork, knife, spoon, and the food classes | Boxed on the stream only |
| People (`PERSON_MAP_LABELS`) | person, dog | Session-only marks, as before |

On the stream, objects are boxed in cyan, and people and dogs in orange. On the map, anchors are drawn as cyan
squares and temporary objects as cyan circles with their age. The temporary marks are also written to
`maps/people.json` under `objects`. `robo people --clear`, a map reset and a map load clear them along with the
people.

- **Range.** An object's range comes from where its box meets the floor, so only floor-standing objects are
  mapped. A wall clock or a plant on a ledge sits above the camera, so its box gives no range: it is boxed but
  not mapped, and never mapped at a wrong distance.
- **Not obstacles yet.** Like person marks, temporary marks are display and data only, and the planner ignores
  them. The ToF and floor sensors still map whatever is physically in the way.
- **On by default.** `OBJECT_MAP_ENABLE` turns all of this off. `tools/landmark_score.py` scores classes on
  this camera's frames (by default every class above). Every object class uses the `OBJECT_MIN_SCORE` bar (0.5) unless `DETECT_MIN_SCORES` gives it its own.

Not in COCO: piano, shoes, door, stairs, cabinets.

Caveats for COCO classes:

- **Bars.** Each class needs its own score bar, set from Coral scores on robot2 frames.
- **Viewpoint.** COCO photos are mostly color and taken from about human eye height. The robot sees from near the
  floor, in grayscale. Large furniture is likely to hold up; small objects will be weak.
- **Bike false positive.** If YOLOX scores the exercise bike as "bicycle", that class could be used to suppress
  person boxes on the bike.

Options for classes outside COCO:

1. **Fine-tune YOLOX-Tiny on a chosen class list** (preferred).
   - Training data: Open Images (CC BY 4.0), which has piano, door, footwear, table, chair, couch, refrigerator,
     cat and dog, plus labelled robot2 frames from the floor-level view.
   - Training needs a GPU. The result runs in the same Coral pipeline at the same cost, and stays Apache-2.0.
2. **Open-vocabulary detectors** (OWLv2, Grounding DINO; both Apache-2.0).
   - They find any named object, with no training.
   - They are too large for the Coral and take seconds per frame on the Pi 5 CPU. That suits occasional queries
     ("find my shoes") while the robot is still, not every frame.
   - YOLO-World, the fast open-vocabulary model, is GPL, so it cannot be bundled.
3. **Models trained on larger label sets** (Objects365, LVIS).
   - These label sets include shoes and pianos.
   - A permissively licensed model small enough for the Edge TPU has not been identified.

Which approach fits depends on the use:

- **Map labels** ("couch here"): COCO classes. Furniture does not move, so detections merged into map marks over
  time are enough even if any single frame misses.
- **Doors for navigation:** doorways are usually found better from depth/ToF and map geometry, since an open door
  appears as a gap.
- **Searching for small items:** the fine-tuned model, or an open-vocabulary model on demand.
