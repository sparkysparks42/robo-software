# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

# import the necessary packages
#from imutils.video import VideoStream
#from imutils.video import FPS
from datetime import datetime
from pathlib import Path
from time import perf_counter
from typing import Optional, Union

import cv2
import numpy as np

from config import (
    CAMERA_DETECTOR_PX_SCALE,
    FACE_DETECT_ACCEL,
    FACE_DETECT_ACCEL_CPU,
    FACE_DETECT_MIN_SCORE,
    FACE_DETECT_MODEL,
    FACE_DETECT_MODEL_SSD,
    FACE_DETECT_MODEL_YUNET,
    FACE_RECOG_ACCEL,
    FACE_RECOG_ACCEL_CPU,
    FACE_RECOG_MAX_DIST,
)
from robot_logging import get_logger
from vision import edgetpu, grid_decode
from vision.enrollment import ENROLLMENT_DIR, load_enrollment

logger = get_logger("vision/facedetect")

# Finding faces: on a Coral when one is present (FACE_DETECT_ACCEL), Google's SSD MobileNet v2 face model on the
# frame plus tiles, or YuNet on the whole frame in one call (FACE_DETECT_MODEL); dlib HOG otherwise -- unchanged
# from before the Coral. Recognizing WHO it is: with faces found on the Coral, a MobileFaceNet on the Coral against
# face_embeddings.pickle (FACE_RECOG_ACCEL); otherwise dlib against encodings.pickle, as before.
_REPO_ROOT = Path(__file__).resolve().parents[1]
FACE_EDGETPU_MODEL_PATH = str(_REPO_ROOT / "models" / "ssd_mobilenet_v2_face_quant_postprocess_edgetpu.tflite")
# YuNet 2023mar (OpenCV Zoo, MIT) fixed at 416x640 (the 640x400 detector image plus 16 rows of padding), heads
# split per level, full int8, entirely on the Edge TPU. Build and provenance: tools/detector_models/README.md.
YUNET_EDGETPU_MODEL_PATH = str(_REPO_ROOT / "models" / "yunet_416x640_int8_edgetpu.tflite")
FACE_LABEL = "face detector"
# InsightFace w600k_mbf (buffalo_s), int8 with a uint8 RGB input, Edge TPU compiled; how it was built:
# Documentation/plan-archive/CORAL_FACE_RECOG.md. 112x112 ArcFace-aligned face in, 512-D embedding out.
RECOG_EDGETPU_MODEL_PATH = str(_REPO_ROOT / "models" / "mobilefacenet_w600k_int8_edgetpu.tflite")
FACE_EMBEDDINGS_PATH = str(ENROLLMENT_DIR / "face_embeddings.pickle")
RECOG_LABEL = "face recognizer"
BACKEND_DLIB = "dlib"
# Where ArcFace-family models expect the eye centers in their 112x112 input (image-left eye first).
ARCFACE_EYES = ((38.2946, 51.6963), (73.5318, 51.5014))
ARCFACE_SIZE = 112
# Include lower-resolution variants to recognize faces across a room.
ENROLL_LOWRES_PX = (64, 48, 36)
# dlib's landmark model expects a HOG-sized box; the Coral face box is ~1.75x wider (forehead, hair).
# Fed raw, 16 of 54 training photos landed the eyes somewhere else (the embedding no longer matched the
# same photo's, distance 0.4-0.9); mapped, 5 (profiles, tiny blurred faces). Fitted on those 54 photos
# (robot1 2026-10-16): HOG width = 0.571 x Coral width, center shifted by these fractions of its size.
LANDMARK_BOX_SCALE = 0.571
LANDMARK_BOX_DX = -0.013
LANDMARK_BOX_DY = 0.039
BACKEND_HOG = "hog"
# The model sees 320x320. A face ~50 px across in a 640x480 frame shrinks to ~25 px there and scored
# 0.31 (robot1, 2026-10-16) vs 0.92 in a 320x240 tile, so each check runs the whole frame (for faces
# close enough to span tiles) plus overlapping tiles at half-tile stride (3x3 for 640x480).
# 320x240 was tuned on the 640x480 image; the tiles scale with the detector image (config.CAMERA_DETECTOR_PX_SCALE)
# so a face of a given size reaches the model at the same pixel size: 271x203 at 640x400, 4x3 tiles + the whole frame.
FACE_TILE_W, FACE_TILE_H = round(320 * CAMERA_DETECTOR_PX_SCALE), round(240 * CAMERA_DETECTOR_PX_SCALE)
# Tiles overlap, so one face comes back several times: drop a box that overlaps a higher-scoring one
# (IoU) or sits mostly inside it (a face clipped at a tile edge).
FACE_NMS_IOU = 0.3
FACE_NMS_CONTAINED = 0.6
# A box within this many pixels of the frame edge is a cut-off face: reported, but not recognized.
FACE_EDGE_MARGIN_PX = 2
_face_detector: Optional[Union[edgetpu.SsdDetector, edgetpu.GridDetector]] = None  # SSD or YuNet, Coral
# The face boxes of the last call that came from YuNet. Its boxes are tight on the face, about the box dlib's
# landmarks want, so they go to dlib as they are instead of through landmark_box (fitted to the SSD's wider box).
# On robot2 (2026-11-05, 21 faces) that matched the SSD path's distance to the enrolled faces (median 0.503 vs
# 0.509); aligning on YuNet's own eye points did not (0.551). Empty on the SSD.
_yunet_boxes: set = set()
_face_backend: Optional[str] = None
_recognizer: Optional["FaceEmbedder"] = None
_known: Optional[tuple] = None  # (names array, unit embeddings N x 512) from face_embeddings.pickle
_landmarks = None  # dlib 5-point shape predictor, loaded with the recognizer

# The names last logged: a line only when the set of faces in view changes (one per face flipped the log
# every frame with two faces in view).
currentname = ()

encodings_file = str(ENROLLMENT_DIR / "encodings.pickle")
logger.info("loading optional face enrollment + face detector...")
data = load_enrollment(encodings_file, "encodings", 128, logger)

def _as_rgb_uint8(image):
    """Normalise a camera frame to the 3-channel RGB uint8 array dlib requires.

    Two separate reasons this is needed, and the crash on 2026-08-03 was the first:

    1. **dlib refuses anything but 3 channels.** The camera runs XRGB8888, so
       `robotcamera.takePicture()` hands back a FOUR-channel array, and
       `face_recognition.face_encodings()` died with

           TypeError: compute_face_descriptor(): incompatible function arguments
           ... img: numpy.ndarray[(rows,cols,3),numpy.uint8]

       which took the whole service down (the exception unwound all the way out of main()).
       Note `face_locations()` accepted the same array without complaining, so the failure only
       surfaced at the encoding step -- which is why this looked like a face-recognition bug rather
       than an image-format one.

    2. **face_recognition wants RGB, and the camera gives BGRA.** picamera2's XRGB8888 is BGRA in
       memory, which is why vision/pipeline.py converts 4-channel frames with COLOR_BGRA2RGB.
       Feeding BGR would not crash -- it would silently degrade recognition, because the encodings
       in encodings.pickle were built from RGB.

    Done here rather than at the call site so every caller is covered; `behaviors/tracking.py`
    passes the raw frame straight through and is not the only path in.
    """
    if image is None:
        return None
    shape = getattr(image, "shape", ())
    if len(shape) == 2:
        return cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)
    channels = int(shape[2]) if len(shape) >= 3 else 0
    if channels == 4:
        return cv2.cvtColor(image, cv2.COLOR_BGRA2RGB)
    if channels == 3:
        # Already 3-channel. Assume OpenCV's BGR convention, which is what every other frame in
        # this repo uses, and hand dlib the RGB it expects.
        return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    if channels == 1:
        return cv2.cvtColor(image[:, :, 0], cv2.COLOR_GRAY2RGB)
    raise ValueError("unsupported image shape for face detection: {}".format(shape))


def init():
    """Pick the face-finding backend once per process and log it. Called lazily by detectFaces()."""
    global _face_detector, _face_backend
    if _face_backend is not None:
        return _face_backend
    t0 = perf_counter()
    yunet = FACE_DETECT_MODEL == FACE_DETECT_MODEL_YUNET
    if not yunet and FACE_DETECT_MODEL != FACE_DETECT_MODEL_SSD:
        logger.error("%s: unknown FACE_DETECT_MODEL %r -- using %r", FACE_LABEL, FACE_DETECT_MODEL,
                     FACE_DETECT_MODEL_SSD)
    interpreter, reason = None, "FACE_DETECT_ACCEL=CPU"
    if FACE_DETECT_ACCEL != FACE_DETECT_ACCEL_CPU:
        interpreter, reason = edgetpu.load_coral(YUNET_EDGETPU_MODEL_PATH if yunet else FACE_EDGETPU_MODEL_PATH,
                                                 FACE_LABEL)
    if interpreter is not None:
        _face_detector = (edgetpu.GridDetector if yunet else edgetpu.SsdDetector)(interpreter, edgetpu.BACKEND_CORAL)
        _face_backend = edgetpu.BACKEND_CORAL
    else:
        _face_backend = BACKEND_HOG
    model = (FACE_DETECT_MODEL_YUNET if yunet else FACE_DETECT_MODEL_SSD) if interpreter is not None else BACKEND_HOG
    edgetpu.timed_log(f"{FACE_LABEL} ({model})", _face_backend, reason, t0)
    if _face_backend == edgetpu.BACKEND_CORAL:
        _init_recognizer()
    else:
        edgetpu.timed_log(RECOG_LABEL, BACKEND_DLIB, "faces not found on the Coral", perf_counter())
    return _face_backend


def _init_recognizer():
    """Load the Coral recognizer (+ enrolled embeddings, if any), or leave _recognizer None and log why.

    The embedder loads even with nobody enrolled: follow-face locks onto a face by its embedding
    (behaviors/face_lock.py). Names then come from the optional dlib enrollment, as before.
    """
    global _known
    t0 = perf_counter()
    if FACE_RECOG_ACCEL == FACE_RECOG_ACCEL_CPU:
        reason = "FACE_RECOG_ACCEL=CPU"
    else:
        enrolled = load_enrollment(FACE_EMBEDDINGS_PATH, "embeddings", 512, logger)
        reason = load_embedder()
        if _recognizer is not None and enrolled["names"]:
            _known = (np.array(enrolled["names"]), _unit(np.array(enrolled["embeddings"], np.float32)))
        elif _recognizer is not None:
            reason = "no Coral enrollment; names from the optional dlib enrollment"
    backend_name = edgetpu.BACKEND_CORAL if _known is not None else BACKEND_DLIB
    edgetpu.timed_log(RECOG_LABEL, backend_name, reason, t0)


def load_embedder():
    """Load the Coral MobileFaceNet + dlib landmarks (no enrolled faces needed: enrollment uses this)."""
    global _recognizer, _landmarks
    interpreter, reason = edgetpu.load_coral(RECOG_EDGETPU_MODEL_PATH, RECOG_LABEL)
    if interpreter is not None:
        import dlib
        import face_recognition_models

        _landmarks = dlib.shape_predictor(face_recognition_models.pose_predictor_five_point_model_location())
        _recognizer = FaceEmbedder(interpreter)
    return reason


def has_embedder():
    """True while the Coral embedder is loaded, i.e. detect_faces_embedded() returns embeddings."""
    return _recognizer is not None


def backend():
    """"coral", "hog", or None before init()."""
    return _face_backend


def _unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


class FaceEmbedder:
    """MobileFaceNet: 112x112 aligned RGB uint8 face -> unit-length 512-D embedding."""

    def __init__(self, interpreter):
        self.interpreter = interpreter
        self.input_index = interpreter.get_input_details()[0]["index"]
        out = interpreter.get_output_details()[0]
        self.output_index = out["index"]
        self.output_scale, self.output_zero = out["quantization"]

    def embed(self, aligned_rgb):
        it = self.interpreter
        it.set_tensor(self.input_index, np.expand_dims(aligned_rgb.astype(np.uint8), axis=0))
        it.invoke()
        raw = it.get_tensor(self.output_index)[0].astype(np.float32)
        return _unit((raw - self.output_zero) * self.output_scale)


def align_face(rgb, box, landmarks):
    """The face in box (top, right, bottom, left), rotated/scaled so its eyes land on ARCFACE_EYES.

    Eye centers come from dlib's 5-point model (corners 0-1 one eye, 2-3 the other, 4 the nose). Two
    points fix a similarity transform exactly; on the training photos this matched or beat using five
    points (from dlib's 68-point model), at ~7 ms on robot1.
    """
    import dlib

    top, right, bottom, left = (int(v) for v in box)
    p = landmarks(rgb, dlib.rectangle(left, top, right, bottom)).parts()
    eyes = sorted([((p[0].x + p[1].x) / 2, (p[0].y + p[1].y) / 2), ((p[2].x + p[3].x) / 2, (p[2].y + p[3].y) / 2)])
    src0, src1 = complex(*eyes[0]), complex(*eyes[1])
    dst0, dst1 = complex(*ARCFACE_EYES[0]), complex(*ARCFACE_EYES[1])
    z = (dst1 - dst0) / (src1 - src0)  # rotation + scale
    t = dst0 - z * src0
    m = np.array([[z.real, -z.imag, t.real], [z.imag, z.real, t.imag]], np.float32)
    return cv2.warpAffine(rgb, m, (ARCFACE_SIZE, ARCFACE_SIZE), borderMode=cv2.BORDER_REPLICATE)


def landmark_box(box):
    """A Coral face box (top, right, bottom, left) as the square HOG-style box dlib's landmarks want."""
    top, right, bottom, left = box
    w, h = right - left, bottom - top
    cx = (left + right) / 2 + LANDMARK_BOX_DX * w
    cy = (top + bottom) / 2 + LANDMARK_BOX_DY * h
    half = LANDMARK_BOX_SCALE * w / 2
    return (cy - half, cx + half, cy + half, cx - half)


def _aligned(rgb, box):
    """The face in a Coral face box, aligned for the recognizer on dlib's landmarks: in the box itself when it came
    from YuNet, else in landmark_box(box)."""
    return align_face(rgb, box if tuple(box) in _yunet_boxes else landmark_box(box), _landmarks)


def coral_embedding(rgb, box):
    """Embedding of the face in a Coral face box -- the same steps for enrollment and recognition."""
    if _recognizer is None:
        raise RuntimeError("face recognizer not initialized")
    return _recognizer.embed(_aligned(rgb, box))


def lowres(aligned_rgb, px):
    """An aligned face as it looks when only px wide: shrunk, slightly blurred, and scaled back up."""
    small = cv2.resize(aligned_rgb, (px, px), interpolation=cv2.INTER_AREA)
    small = cv2.GaussianBlur(small, (3, 3), 0.6)
    return cv2.resize(small, (ARCFACE_SIZE, ARCFACE_SIZE), interpolation=cv2.INTER_LINEAR)


def enrollment_embeddings(rgb, box):
    """The face in a Coral face box as enrolled: sharp, plus as it looks at each ENROLL_LOWRES_PX width."""
    if _recognizer is None:
        raise RuntimeError("face recognizer not initialized")
    aligned = _aligned(rgb, box)
    return [_recognizer.embed(aligned)] + [_recognizer.embed(lowres(aligned, px)) for px in ENROLL_LOWRES_PX]


def _vote(names_matched):
    """Most votes wins (a tie goes to whichever matched first); none -> "Unknown"."""
    counts: dict[str, int] = {}
    for name in names_matched:
        counts[str(name)] = counts.get(str(name), 0) + 1
    return max(counts.items(), key=lambda item: item[1])[0] if counts else "Unknown"


def _coral_name(embedding):
    if _known is None:
        raise RuntimeError("face recognizer not initialized")
    names, embeddings = _known
    dist = 1.0 - embeddings @ embedding
    name = _vote(names[dist <= FACE_RECOG_MAX_DIST])
    closest: dict[str, float] = {}
    for n, d in zip(names, dist):
        closest[str(n)] = min(closest.get(str(n), 9.0), float(d))
    logger.debug("%s: %s, closest %s", RECOG_LABEL, name,
                 " ".join(f"{k}={v:.3f}" for k, v in sorted(closest.items(), key=lambda kv: kv[1])))
    return name


def _dlib_names(rgb, boxes, face_recognition):
    if not data["names"]:
        return ["Unknown"] * len(boxes)
    names = []
    for encoding in face_recognition.face_encodings(rgb, boxes):
        matches = face_recognition.compare_faces(data["encodings"], encoding)
        names.append(_vote([data["names"][i] for i, m in enumerate(matches) if m]))
    return names


def _tile_origins(size, tile):
    if size <= tile:
        return [0]
    origins = list(range(0, size - tile + 1, tile // 2))
    if origins[-1] != size - tile:
        origins.append(size - tile)
    return origins


def _suppress(candidates):
    """candidates: [(score, (top, right, bottom, left))]; keep the best of each overlapping cluster."""
    kept = []
    for score, box in sorted(candidates, key=lambda c: c[0], reverse=True):
        t, r, b, left = box
        area = max(1, (r - left) * (b - t))
        duplicate = False
        for _, (kt, kr, kb, kl) in kept:
            iw = min(r, kr) - max(left, kl)
            ih = min(b, kb) - max(t, kt)
            if iw <= 0 or ih <= 0:
                continue
            inter = iw * ih
            k_area = max(1, (kr - kl) * (kb - kt))
            if inter / (area + k_area - inter) > FACE_NMS_IOU or inter / min(area, k_area) > FACE_NMS_CONTAINED:
                duplicate = True
                break
        if not duplicate:
            kept.append((score, box))
    return [box for _, box in kept]


def _coral_face_boxes(rgb):
    """Face boxes as face_recognition's (top, right, bottom, left) from the Coral face model in use."""
    detector = _face_detector
    if detector is None:
        raise RuntimeError("face detector not initialized")
    _yunet_boxes.clear()
    if isinstance(detector, edgetpu.GridDetector):
        return _yunet_face_boxes(rgb, detector)
    return _ssd_face_boxes(rgb, detector)


def _yunet_face_boxes(rgb, detector):
    """YuNet on the whole image in one call; records its boxes in _yunet_boxes."""
    H, W = rgb.shape[:2]
    boxed, r = grid_decode.letterbox(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), detector.input_hw)  # YuNet is BGR
    boxes = []
    for _score, (x, y, w, h), _points in grid_decode.yunet(detector.run(boxed), detector.input_hw,
                                                           FACE_DETECT_MIN_SCORE):
        top, left = int(max(0, y / r)), int(max(0, x / r))
        bottom, right = int(min(H - 1, (y + h) / r)), int(min(W - 1, (x + w) / r))
        if bottom <= top or right <= left:
            continue
        box = (top, right, bottom, left)
        boxes.append(box)
        _yunet_boxes.add(box)
    return boxes


def _ssd_face_boxes(rgb, detector):
    """The SSD face model on the full frame plus tiles."""
    in_h, in_w = detector.input_hw
    H, W = rgb.shape[:2]
    regions = [(0, 0, W, H)]
    if W > FACE_TILE_W or H > FACE_TILE_H:
        tw, th = min(FACE_TILE_W, W), min(FACE_TILE_H, H)
        regions += [(x, y, tw, th) for y in _tile_origins(H, th) for x in _tile_origins(W, tw)]
    candidates = []
    for x0, y0, rw, rh in regions:
        crop = np.ascontiguousarray(rgb[y0:y0 + rh, x0:x0 + rw])
        for (y1, x1, y2, x2), _class_id, score in detector.run(cv2.resize(crop, (in_w, in_h))):
            if score < FACE_DETECT_MIN_SCORE:
                continue
            top = int(max(0, y0 + y1 * rh))
            left = int(max(0, x0 + x1 * rw))
            bottom = int(min(H - 1, y0 + y2 * rh))
            right = int(min(W - 1, x0 + x2 * rw))
            if bottom <= top or right <= left:
                continue
            # A face cut off by a tile edge that is INSIDE the frame is a half face: drop it. Tiles
            # overlap by half, so a face up to half a tile appears whole in another tile, and bigger
            # ones come from the full-frame pass. robot1 2026-10-16: person_a's face cut at the bottom of
            # the middle tile row (y=360) was recognized as "person_b" at 0.56 and could outscore the
            # whole face in _suppress.
            m = FACE_EDGE_MARGIN_PX
            if (
                (x0 > 0 and left <= x0 + m)
                or (y0 > 0 and top <= y0 + m)
                or (x0 + rw < W and right >= x0 + rw - 1 - m)
                or (y0 + rh < H and bottom >= y0 + rh - 1 - m)
            ):
                continue
            candidates.append((score, (top, right, bottom, left)))
    return _suppress(candidates)


def _touches_edge(box, width, height):
    """True for a face box at the frame edge, i.e. a face the frame cuts off.

    The Coral face model finds half faces that dlib HOG never did, and dlib's fingerprint of half
    a face is unreliable: on robot1 (2026-10-16) person_a's face cut off at the right edge, mid-turn,
    matched "person_d" at distance 0.60, right at the 0.6 cutoff, while his whole face matched himself at
    0.39-0.49. A wrong name is worse than "Unknown", and skipping dlib also saves its ~450 ms.
    """
    top, right, bottom, left = box
    m = FACE_EDGE_MARGIN_PX
    return left <= m or top <= m or right >= width - 1 - m or bottom >= height - 1 - m


def _find_faces(rgb, face_recognition):
    global _face_backend, _face_detector
    if init() == edgetpu.BACKEND_CORAL:
        try:
            return _coral_face_boxes(rgb)
        except Exception:
            # Only for Coral errors that raise; an unplug aborts the process instead (vision/edgetpu.py).
            logger.error("%s: Coral inference failed -- switching to dlib HOG", FACE_LABEL, exc_info=True)
            _face_backend, _face_detector = BACKEND_HOG, None
            if edgetpu.power_cycle_coral(FACE_LABEL, "failed during inference"):
                _face_backend = None  # the next call loads onto the freshly powered Coral
    return face_recognition.face_locations(rgb, model="hog")


def detectFaces(image):
    boxes, names, _embeddings = detect_faces_embedded(image)
    return boxes, names


def detect_faces_embedded(image):
    """detectFaces() plus each face's unit 512-D Coral embedding (None where there is none).

    An embedding is computed whenever the Coral embedder is loaded, enrolled faces or not, and never
    for a face cut off by the frame edge (_touches_edge); on dlib every entry is None.
    """
    global currentname
    global data

    # Deferred so this module (and its callers, e.g. behaviors/common.py) stays importable
    # without dlib/face_recognition installed -- same pattern as vision/vision_proc.py's
    # hardware-only imports.
    import face_recognition

    from vision.pipeline import detector_image

    # dlib needs 3-channel RGB; the camera delivers 4-channel BGRA. See _as_rgb_uint8.
    rgb = _as_rgb_uint8(image)
    if rgb is None:
        return [], [], []
    full_h, full_w = rgb.shape[:2]
    # Found and recognized on the detector image; the boxes go back in the caller's pixels.
    rgb, factor = detector_image(rgb)

    # Detect the face boxes
    time1 = datetime.now()
    boxes = _find_faces(rgb, face_recognition)
    time2 = datetime.now() - time1

    # recognize each face -- except, on the Coral path, a face cut off by the frame edge: it is
    # reported as "Unknown" without recognition (see _touches_edge)
    H, W = rgb.shape[:2]
    recognize = [_face_backend != edgetpu.BACKEND_CORAL or not _touches_edge(box, W, H) for box in boxes]
    to_recognize = [b for b, ok in zip(boxes, recognize) if ok]
    recognized = None
    embedded = None
    if _recognizer is not None:
        try:
            embedded = [coral_embedding(rgb, box) for box in to_recognize]
            if _known is not None:
                recognized = [_coral_name(e) for e in embedded]
        except Exception:
            # Only for Coral errors that raise; an unplug aborts the process instead (vision/edgetpu.py).
            logger.error("%s: Coral inference failed -- switching to dlib", RECOG_LABEL, exc_info=True)
            _disable_recognizer()
            embedded = None
    if recognized is None:
        recognized = _dlib_names(rgb, to_recognize, face_recognition)

    recognized_iter = iter(recognized)
    names = [next(recognized_iter) if ok else "Unknown" for ok in recognize]
    embedded_iter = iter(embedded or [None] * len(to_recognize))
    embeddings = [next(embedded_iter) if ok else None for ok in recognize]
    if tuple(sorted(names)) != currentname:
        currentname = tuple(sorted(names))
        logger.info("faces: %s", ", ".join(currentname) or "none")
    if factor != 1:
        boxes = [
            (int(top * factor), min(full_w - 1, int(right * factor)), min(full_h - 1, int(bottom * factor)),
             int(left * factor))
            for top, right, bottom, left in boxes
        ]
    return boxes, names, embeddings


def _disable_recognizer():
    global _recognizer, _known, _landmarks
    _recognizer, _known, _landmarks = None, None, None
    

def overlayBoxesNames(image, boxes, names):
    # loop over the recognized faces
    for ((top, right, bottom, left), name) in zip(boxes, names):
        # draw the predicted face name on the image - color is in BGR
        cv2.rectangle(image, (left, top), (right, bottom),
            (0, 255, 225), 2)
        y = top - 15 if top - 15 > 15 else top + 15
        cv2.putText(image, name, (left, y), cv2.FONT_HERSHEY_SIMPLEX,
            .8, (0, 255, 255), 2)
    return image
        
def overlayBoxes(image, faces):
    for (x, y, w, h) in faces:
        cv2.rectangle(image, (x, y), (x + w, y + h), (0, 255, 0))
    return image
    
    
def faceDetectInitCv2():
    face_detector = cv2.CascadeClassifier(str(Path(cv2.data.haarcascades) / "haarcascade_frontalface_default.xml"))
    logger.info("found and loaded face detect module")
    return face_detector

def findfaceCv2(image, face_detector):
    faces = face_detector.detectMultiScale(image, 1.1, 5)
    logger.debug("faces = \n%s", faces)
    return faces
    

    
    
