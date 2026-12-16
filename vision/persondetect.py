# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""COCO person/object detector: SSD MobileNet v2 or YOLOX-Tiny, quantized (config.PERSON_DETECT_MODEL).

Runs on a Coral USB Edge TPU when one is plugged in and its driver loads, on the CPU otherwise
(config.PERSON_DETECT_ACCEL). Coral plumbing and its failure modes: vision/edgetpu.py. Driver
install and runtime setup: Documentation/SETUP.md. Either model's results come back in the same form
(normalized box, coco_labels.txt id, score), so the score bars and everything after them are shared.
"""

from pathlib import Path
from time import perf_counter
from typing import Optional, Union

from config import (
    DETECT_MIN_SCORES,
    OBJECT_MIN_SCORE,
    PERSON_DETECT_ACCEL,
    PERSON_DETECT_ACCEL_CPU,
    PERSON_DETECT_MODEL,
    PERSON_DETECT_MODEL_SSD,
    PERSON_DETECT_MODEL_YOLOX,
)
from robot_logging import get_logger
from vision import edgetpu, grid_decode

logger = get_logger("vision/persondetect")

REPO_ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = REPO_ROOT / "models"
MODEL_PATH = str(MODEL_DIR / "mobilenet_ssd_v2_coco_quant_postprocess.tflite")
# The same network compiled for the Edge TPU (Google's canned_models build); it scores this repo's
# test frames identically to MODEL_PATH (2026-10-16).
EDGETPU_MODEL_PATH = str(MODEL_DIR / "mobilenet_ssd_v2_coco_quant_postprocess_edgetpu.tflite")
# YOLOX-Tiny (Megvii, Apache-2.0) at 256x416, heads split per level, full int8; the _edgetpu build runs entirely
# on the Edge TPU. Build and provenance: tools/detector_models/README.md.
YOLOX_MODEL_PATH = str(MODEL_DIR / "yolox_tiny_256x416_int8.tflite")
YOLOX_EDGETPU_MODEL_PATH = str(MODEL_DIR / "yolox_tiny_256x416_int8_edgetpu.tflite")
# Grid cells scoring under this are not decoded: below every bar and the clue bar.
YOLOX_DECODE_MIN_SCORE = 0.25
LABELS_PATH = str(MODEL_DIR / "coco_labels.txt")
LABEL = "person detector"


def _load_labels(path):
    labels = {}
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(maxsplit=1)
            if parts[0].isdigit() and len(parts) > 1:
                labels[int(parts[0])] = parts[1].strip()
            else:
                labels[len(labels)] = line
    return labels


_labels = _load_labels(LABELS_PATH)
# YOLOX's class index i is the i-th label of coco_labels.txt in id order (the 80 COCO classes); the SSD's class
# ids are the file's own (COCO's 90-id numbering with gaps).
_yolox_ids = sorted(_labels)
_detector: Optional[Union[edgetpu.SsdDetector, edgetpu.GridDetector]] = None  # SSD or YOLOX, after init()


def _model():
    """(model name, CPU model path, Edge TPU model path, detector class) for config.PERSON_DETECT_MODEL."""
    if PERSON_DETECT_MODEL == PERSON_DETECT_MODEL_YOLOX:
        return PERSON_DETECT_MODEL_YOLOX, YOLOX_MODEL_PATH, YOLOX_EDGETPU_MODEL_PATH, edgetpu.GridDetector
    if PERSON_DETECT_MODEL != PERSON_DETECT_MODEL_SSD:
        logger.error("%s: unknown PERSON_DETECT_MODEL %r -- using %r", LABEL, PERSON_DETECT_MODEL,
                     PERSON_DETECT_MODEL_SSD)
    return PERSON_DETECT_MODEL_SSD, MODEL_PATH, EDGETPU_MODEL_PATH, edgetpu.SsdDetector


def init():
    global _detector
    if _detector is not None:
        return _detector
    t0 = perf_counter()
    name, cpu_path, edgetpu_path, cls = _model()
    interpreter, reason = None, "PERSON_DETECT_ACCEL=CPU"
    if PERSON_DETECT_ACCEL != PERSON_DETECT_ACCEL_CPU:
        interpreter, reason = edgetpu.load_coral(edgetpu_path, LABEL)
    if interpreter is not None:
        _detector = cls(interpreter, edgetpu.BACKEND_CORAL)
    else:
        _detector = cls(edgetpu.load_cpu(cpu_path), edgetpu.BACKEND_CPU)
    edgetpu.timed_log(f"{LABEL} ({name})", _detector.backend, reason, t0)
    return _detector


def _cpu_fallback(detector):
    """The same model on the CPU, after a Coral call raised."""
    _, cpu_path, _, cls = _model()
    return cls(edgetpu.load_cpu(cpu_path), edgetpu.BACKEND_CPU)


def _run(detector, img):
    """[(y1, x1, y2, x2 normalized to img), coco_labels.txt id, score] from either model. img: RGB uint8."""
    import cv2

    if not isinstance(detector, edgetpu.GridDetector):  # the SSD: squeezed to its input, boxes from the model
        h, w = detector.input_hw
        if img.shape[0] != h or img.shape[1] != w:
            img = cv2.resize(img, (w, h))
        return detector.run(img)

    H, W = img.shape[:2]
    boxed, r = grid_decode.letterbox(cv2.cvtColor(img, cv2.COLOR_RGB2BGR), detector.input_hw)  # YOLOX is BGR
    out = []
    for score, cls, (x, y, w, h) in grid_decode.yolox(detector.run(boxed), detector.input_hw, YOLOX_DECODE_MIN_SCORE):
        x1, y1 = max(0.0, x / r / W), max(0.0, y / r / H)
        x2, y2 = min(1.0, (x + w) / r / W), min(1.0, (y + h) / r / H)
        out.append(((y1, x1, y2, x2), _yolox_ids[cls] if cls < len(_yolox_ids) else -1, score))
    return out


def backend():
    """"coral", "cpu", or None before init()."""
    return None if _detector is None else _detector.backend


def detect_targets(image_rgb, targets=("person", "dog"), min_score=None):
    """Detections of `targets` as [{"label", "score", "box": [x1, y1, x2, y2] pixels}]. Each label is held to
    config.DETECT_MIN_SCORES (the one bar every consumer and the stream boxes share); `min_score` overrides it
    for all labels (offline tools only)."""
    return detect_targets_and_clues(image_rgb, targets, min_score=min_score)[0]


def detect_targets_and_clues(image_rgb, targets=("person", "dog"), min_score=None, clue_min_score=None):
    """(detections as detect_targets(), person clues): the clues are people scoring from `clue_min_score` up to
    under the person bar -- not detections (nothing acts on one as a person), but a lost-person search uses them
    as hints of where to look (behaviors/person_search.py). No clues when clue_min_score is None."""
    global _detector
    from vision.pipeline import detector_image

    detector = init()
    img, _ = detector_image(image_rgb)  # boxes are normalized, so they map straight back onto image_rgb
    try:
        results = _run(detector, img)
    except Exception:
        if detector.backend != edgetpu.BACKEND_CORAL:
            raise
        # Only for Coral errors that raise; an unplug aborts the process instead (vision/edgetpu.py).
        logger.error("%s: Coral inference failed -- switching to CPU", LABEL, exc_info=True)
        _detector = detector = _cpu_fallback(detector)
        results = _run(detector, img)
        if edgetpu.power_cycle_coral(LABEL, "failed during inference"):
            _detector = None  # the next call loads onto the freshly powered Coral

    H, W = image_rgb.shape[:2]
    out, clues = [], []
    for (y1, x1, y2, x2), class_id, score in results:
        label = _labels.get(class_id, str(class_id)).lower()
        if label not in targets:
            continue
        bar = DETECT_MIN_SCORES.get(label, OBJECT_MIN_SCORE) if min_score is None else min_score
        if score >= bar:
            sink = out
        elif label == "person" and clue_min_score is not None and score >= clue_min_score:
            sink = clues
        else:
            continue
        sink.append({
            "label": label,
            "score": score,
            "box": [
                int(max(0, x1 * W)),
                int(max(0, y1 * H)),
                int(min(W - 1, x2 * W)),
                int(min(H - 1, y2 * H)),
            ],
        })
    return out, clues


DETECTION_COLOR = (0, 140, 255)  # orange: people and dogs
OBJECT_COLOR = (200, 200, 0)  # cyan: household objects (config.OBJECT_LABELS), the colour of map landmarks


def overlay_detections(bgr, detections, color=DETECTION_COLOR):
    """Draw detect_targets() results on a BGR stream frame: a box and "person 0.87" above it.

    Orange for people and dogs, so they stand apart from the face boxes (facedetect.overlayBoxesNames, yellow);
    objects pass OBJECT_COLOR."""
    import cv2

    for d in detections:
        x1, y1, x2, y2 = (int(v) for v in d["box"])
        cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 2)
        label = "%s %.2f" % (d["label"], d["score"])
        y = y1 - 6 if y1 > 18 else y1 + 16
        cv2.putText(bgr, label, (x1 + 2, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    return bgr


def overlay_clues(bgr, clues):
    """Draw detect_targets_and_clues() clues: a thin grey box and "? 0.42" -- below the person bar, so not a
    person to anything, only a hint for a lost-person search. Orange still means a detection."""
    import cv2

    for d in clues:
        x1, y1, x2, y2 = (int(v) for v in d["box"])
        cv2.rectangle(bgr, (x1, y1), (x2, y2), (150, 150, 150), 1)
        y = y1 - 6 if y1 > 18 else y1 + 16
        cv2.putText(bgr, "? %.2f" % d["score"], (x1 + 2, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1)
    return bgr
