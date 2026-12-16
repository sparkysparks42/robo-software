# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Coral USB Edge TPU backends (vision/edgetpu.py, persondetect.py, facedetect.py), hardware-tested 2026-10-16.

Person detection and face finding use a Coral when one is enumerated and ai-edge-litert can load the
driver, and fall back to the CPU (person) or dlib HOG (faces) otherwise, on a forced-CPU setting, or
when a Coral call raises. SSD outputs are read by name and only up to `count` (positional order and
stale entries past `count` bit the face model on hardware). Faces are found on the full frame plus
half-overlapping 320x240 tiles, with duplicates merged. Faces found on the Coral are recognized on it
too (MobileFaceNet against face_embeddings.pickle), with dlib as the fallback. No TFLite, Coral or dlib
is needed: the interpreter, delegate, sysfs, dlib and face_recognition are all faked.
"""

import pickle
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from config import FACE_RECOG_ACCEL_AUTO
from vision import edgetpu, facedetect, persondetect

_NAMES = [
    "TFLite_Detection_PostProcess",
    "TFLite_Detection_PostProcess:1",
    "TFLite_Detection_PostProcess:2",
    "TFLite_Detection_PostProcess:3",
]


class _FakeInterpreter:
    """SSD-shaped interpreter. Output tensors are listed in a scrambled positional order on purpose."""

    instances: list = []
    fail_on_coral = False

    def __init__(self, model_path, experimental_delegates=None, num_threads=None):
        self.model_path = str(model_path)
        self.on_coral = bool(experimental_delegates)
        self.side = 320 if "face" in self.model_path else 300
        # (boxes, classes, scores, count); entries past `count` are stale and must never be read
        self.result = ([[0.1, 0.1, 0.9, 0.9], [0.0, 0.0, 1.0, 1.0]], [0.0, 17.0], [0.8, 0.99], 1)
        self.invokes = 0
        _FakeInterpreter.instances.append(self)

    def allocate_tensors(self):
        pass

    def get_input_details(self):
        return [{"index": 0, "shape": [1, self.side, self.side, 3], "dtype": np.uint8}]

    def get_output_details(self):
        return [{"index": i, "name": _NAMES[i], "quantization": (1.0, 0)} for i in (3, 0, 2, 1)]

    def set_tensor(self, index, value):
        assert value.shape == (1, self.side, self.side, 3)

    def invoke(self):
        self.invokes += 1
        if self.on_coral and _FakeInterpreter.fail_on_coral:
            raise RuntimeError("USB transfer error")

    def get_tensor(self, index):
        boxes, classes, scores, count = self.result
        return [np.array([boxes]), np.array([classes]), np.array([scores]), np.array([float(count)])][index]


class _Tflite:
    """Stands in for edgetpu.tflite(): returns the fake interpreter and a recording load_delegate."""

    def __init__(self, delegate_ok=True, has_delegate=True):
        self.delegate_ok = delegate_ok
        self.has_delegate = has_delegate
        self.delegate_loads = 0

    def load_delegate(self, library):
        self.delegate_loads += 1
        if not self.delegate_ok:
            raise ValueError("Failed to load delegate from %s\n" % library)
        return object()

    def __call__(self):
        return _FakeInterpreter, (self.load_delegate if self.has_delegate else None)


class _Base(unittest.TestCase):
    def setUp(self):
        _FakeInterpreter.instances = []
        _FakeInterpreter.fail_on_coral = False
        persondetect._detector = None
        facedetect._face_detector = None
        facedetect._face_backend = None
        facedetect._disable_recognizer()
        self.addCleanup(facedetect._disable_recognizer)
        self.tflite = _Tflite()
        self.coral = True
        patches = [
            patch.object(edgetpu, "tflite", self.tflite),
            patch.object(edgetpu, "coral_present", lambda *a: self.coral),
            # never the real `sudo uhubctl`; PowerCycleTest and LoadCoralRecoveryTest cover it
            patch.object(edgetpu, "power_cycle_coral", lambda *a, **k: False),
            patch.object(edgetpu.logger, "warning"),
            patch.object(edgetpu.logger, "info"),
            patch.object(persondetect.logger, "error"),
            patch.object(facedetect.logger, "error"),
            patch.object(facedetect.logger, "warning"),
            patch.object(facedetect, "data", {"names": ["person_a", "person_b"],
                                             "encodings": np.ones((2, 128))}),
            # recognition on dlib unless a test turns the Coral recognizer on (needs dlib, faked there)
            patch.object(facedetect, "FACE_RECOG_ACCEL", facedetect.FACE_RECOG_ACCEL_CPU),
            # the 640x480 tiles these tests are written around, whatever CAMERA_MODEL this runs under
            patch.object(facedetect, "FACE_TILE_W", 320),
            patch.object(facedetect, "FACE_TILE_H", 240),
            # the SSD paths these tests are written around (YOLOX and YuNet are the defaults)
            patch.object(persondetect, "PERSON_DETECT_MODEL", persondetect.PERSON_DETECT_MODEL_SSD),
            patch.object(facedetect, "FACE_DETECT_MODEL", facedetect.FACE_DETECT_MODEL_SSD),
        ]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)


class CoralPresentTest(unittest.TestCase):
    def _sysfs(self, devices):
        root = Path(tempfile.mkdtemp())
        self.addCleanup(lambda: __import__("shutil").rmtree(root, ignore_errors=True))
        for name, ids in devices.items():
            (root / name).mkdir()
            if ids is not None:
                (root / name / "idVendor").write_text(ids[0] + "\n")
                (root / name / "idProduct").write_text(ids[1] + "\n")
        return root

    def test_pre_and_post_firmware_ids_count(self):
        self.assertTrue(edgetpu.coral_present(self._sysfs({"2-1": ("1a6e", "089a")})))
        self.assertTrue(edgetpu.coral_present(self._sysfs({"2-1": ("18d1", "9302")})))

    def test_other_devices_and_unreadable_entries_do_not(self):
        root = self._sysfs({"usb1": None, "1-1.3": ("4c4a", "4155"), "1-1": ("2109", "3431")})
        self.assertFalse(edgetpu.coral_present(root))

    def test_missing_sysfs_is_not_a_coral(self):
        self.assertFalse(edgetpu.coral_present(Path("/nonexistent/usb/devices")))


class _Run:
    """Stands in for subprocess.run: records the command; the power-on brings the Coral back in boot mode."""

    def __init__(self, sysfs=None, returncode=0, raises=None):
        self.sysfs = sysfs
        self.returncode = returncode
        self.raises = raises
        self.calls = []

    def __call__(self, cmd, **kwargs):
        self.calls.append(cmd)
        if self.raises:
            raise self.raises
        if self.sysfs is not None and self.returncode == 0:
            dev = self.sysfs / "2-2"
            dev.mkdir(exist_ok=True)
            (dev / "idVendor").write_text("1a6e\n")
            (dev / "idProduct").write_text("089a\n")
        return types.SimpleNamespace(returncode=self.returncode, stdout="", stderr="uhubctl: no hub")


class PowerCycleTest(unittest.TestCase):
    def setUp(self):
        self.dir = Path(tempfile.mkdtemp())
        self.addCleanup(lambda: __import__("shutil").rmtree(self.dir, ignore_errors=True))
        self.sysfs = self.dir / "usb"
        self.sysfs.mkdir()
        self.stamp = self.dir / "stamp"
        for name in ("warning", "error"):
            p = patch.object(edgetpu.logger, name)
            p.start()
            self.addCleanup(p.stop)
        p = patch.object(edgetpu, "REENUMERATE_TIMEOUT_S", 0.3)
        p.start()
        self.addCleanup(p.stop)

    def cycle(self, run):
        return edgetpu.power_cycle_coral("test", "is unusable", stamp=self.stamp, run=run,
                                         usb_devices_dir=self.sysfs)

    def test_cycles_the_configured_hub_and_waits_for_the_coral(self):
        run = _Run(self.sysfs)
        self.assertTrue(self.cycle(run))
        (cmd,) = run.calls
        self.assertEqual(cmd[:3], ["sudo", "-n", edgetpu.UHUBCTL])
        self.assertEqual(cmd[3:7], ["-l", edgetpu.CORAL_USB_POWER_HUB, "-a", "cycle"])
        self.assertTrue(self.stamp.exists())

    def test_cooldown_blocks_a_second_cycle(self):
        self.assertTrue(self.cycle(_Run(self.sysfs)))
        run = _Run(self.sysfs)
        self.assertFalse(self.cycle(run))
        self.assertEqual(run.calls, [])

    def test_expired_cooldown_cycles_again(self):
        self.stamp.touch()
        old = self.stamp.stat().st_mtime - edgetpu.CORAL_POWER_CYCLE_COOLDOWN_S - 1
        __import__("os").utime(self.stamp, (old, old))
        self.assertTrue(self.cycle(_Run(self.sysfs)))

    def test_switched_off(self):
        run = _Run(self.sysfs)
        with patch.object(edgetpu, "CORAL_USB_POWER_CYCLE", False):
            self.assertFalse(self.cycle(run))
        self.assertEqual(run.calls, [])

    def test_uhubctl_failure_or_missing(self):
        self.assertFalse(self.cycle(_Run(self.sysfs, returncode=1)))
        self.stamp.unlink()
        self.assertFalse(self.cycle(_Run(self.sysfs, raises=FileNotFoundError("sudo"))))

    def test_coral_that_never_comes_back(self):
        self.assertFalse(self.cycle(_Run(None)))


class LoadCoralRecoveryTest(_Base):
    def setUp(self):
        super().setUp()
        self.cycles = []
        p = patch.object(edgetpu, "power_cycle_coral", self._cycle)
        p.start()
        self.addCleanup(p.stop)
        for name in ("error",):
            p = patch.object(edgetpu.logger, name)
            p.start()
            self.addCleanup(p.stop)
        self.cycle_ok = True
        self.heal = True

    def _cycle(self, label, why):
        self.cycles.append(why)
        if self.cycle_ok and self.heal:
            self.tflite.delegate_ok = True
            self.coral = True
        return self.cycle_ok

    def _load(self):
        model = Path(tempfile.mkdtemp()) / "m_edgetpu.tflite"
        model.write_bytes(b"")
        return edgetpu.load_coral(model, "test")

    def test_failed_delegate_power_cycles_and_retries(self):
        self.tflite.delegate_ok = False
        interpreter, reason = self._load()
        self.assertIsNotNone(interpreter)
        self.assertEqual(reason, "Coral detected")
        self.assertEqual(len(self.cycles), 1)
        self.assertEqual(self.tflite.delegate_loads, 2)

    def test_still_failing_after_the_cycle_falls_back(self):
        self.tflite.delegate_ok = False
        self.heal = False
        interpreter, reason = self._load()
        self.assertIsNone(interpreter)
        self.assertEqual(reason, "Coral fallback")
        self.assertEqual(self.tflite.delegate_loads, 2)

    def test_error_text_is_logged_on_one_line(self):
        self.tflite.delegate_ok = False
        self.cycle_ok = False
        self._load()
        msg = edgetpu.logger.warning.call_args[0]
        self.assertNotIn("\n", msg[0] % msg[1:])

    def test_no_cycle_no_retry(self):
        self.tflite.delegate_ok = False
        self.cycle_ok = False
        interpreter, _ = self._load()
        self.assertIsNone(interpreter)
        self.assertEqual(self.tflite.delegate_loads, 1)

    def test_missing_coral_cycles_only_when_expected(self):
        self.coral = False
        self.assertEqual(self._load(), (None, "no Coral on USB"))
        self.assertEqual(self.cycles, [])
        with patch.object(edgetpu, "CORAL_EXPECTED", True):
            interpreter, reason = self._load()
        self.assertEqual(self.cycles, ["is not on USB"])
        self.assertEqual(reason, "Coral detected")

    def test_inference_failure_power_cycles_and_reloads(self):
        persondetect.init()
        self.assertEqual(persondetect._detector.backend, edgetpu.BACKEND_CORAL)
        _FakeInterpreter.fail_on_coral = True
        out = persondetect.detect_targets(np.zeros((300, 300, 3), np.uint8), targets=("person",), min_score=0.4)
        self.assertEqual(len(out), 1, "this frame still comes from the CPU fallback")
        self.assertEqual(self.cycles, ["failed during inference"])
        self.assertIsNone(persondetect._detector)


class SsdDetectorTest(_Base):
    def test_outputs_by_name_and_only_up_to_count(self):
        detector = edgetpu.SsdDetector(_FakeInterpreter("m.tflite"), edgetpu.BACKEND_CPU)
        results = detector.run(np.zeros((300, 300, 3), np.uint8))
        self.assertEqual(len(results), 1)
        box, class_id, score = results[0]
        self.assertEqual((class_id, round(score, 2)), (0, 0.8))
        self.assertEqual([round(v, 2) for v in box], [0.1, 0.1, 0.9, 0.9])


class PersonBackendTest(_Base):
    def _frame(self):
        return np.zeros((480, 640, 3), np.uint8)

    def test_coral_when_present(self):
        out = persondetect.detect_targets(self._frame(), targets=("person",), min_score=0.4)
        self.assertEqual(persondetect.backend(), edgetpu.BACKEND_CORAL)
        self.assertEqual(self.tflite.delegate_loads, 1)
        self.assertEqual(out, [{"label": "person", "score": 0.8, "box": [64, 48, 576, 432]}])
        self.assertTrue(_FakeInterpreter.instances[0].model_path.endswith("_edgetpu.tflite"))

    def test_default_bar_is_the_shared_per_label_score(self):
        # One bar for the stream's boxes and every behavior (config.DETECT_MIN_SCORES); the fake scores 0.8.
        with patch.object(persondetect, "DETECT_MIN_SCORES", {"person": 0.85}):
            self.assertEqual(persondetect.detect_targets(self._frame(), targets=("person",)), [])
        with patch.object(persondetect, "DETECT_MIN_SCORES", {"person": 0.8}):
            self.assertEqual(len(persondetect.detect_targets(self._frame(), targets=("person",))), 1)

    def test_a_person_under_the_bar_is_a_clue_not_a_detection(self):
        with patch.object(persondetect, "DETECT_MIN_SCORES", {"person": 0.85}):
            dets, clues = persondetect.detect_targets_and_clues(self._frame(), targets=("person",), clue_min_score=0.3)
            self.assertEqual((dets, len(clues)), ([], 1))
            self.assertEqual(persondetect.detect_targets_and_clues(self._frame(), targets=("person",))[1], [])
            out = persondetect.overlay_clues(np.zeros((480, 640, 3), np.uint8), clues)
        self.assertGreater(int(out.sum()), 0)

    def test_cpu_when_no_coral(self):
        self.coral = False
        persondetect.init()
        self.assertEqual(persondetect.backend(), edgetpu.BACKEND_CPU)
        self.assertEqual(self.tflite.delegate_loads, 0)

    def test_cpu_setting_never_touches_the_coral(self):
        with patch.object(persondetect, "PERSON_DETECT_ACCEL", persondetect.PERSON_DETECT_ACCEL_CPU):
            persondetect.init()
        self.assertEqual(persondetect.backend(), edgetpu.BACKEND_CPU)
        self.assertEqual(self.tflite.delegate_loads, 0)

    def test_cpu_when_delegate_fails(self):
        self.tflite.delegate_ok = False
        persondetect.init()
        self.assertEqual(persondetect.backend(), edgetpu.BACKEND_CPU)
        self.assertFalse(_FakeInterpreter.instances[-1].model_path.endswith("_edgetpu.tflite"))

    def test_cpu_when_edgetpu_model_missing(self):
        with patch.object(persondetect, "EDGETPU_MODEL_PATH", "/nonexistent_edgetpu.tflite"):
            persondetect.init()
        self.assertEqual(persondetect.backend(), edgetpu.BACKEND_CPU)
        self.assertEqual(self.tflite.delegate_loads, 0)

    def test_tflite_runtime_only_venv_runs_on_cpu(self):
        # A restored pre-Coral robotenv: never load the TF 2.19 driver into tflite-runtime 2.14.
        self.tflite.has_delegate = False
        persondetect.init()
        self.assertEqual(persondetect.backend(), edgetpu.BACKEND_CPU)

    def test_coral_raise_switches_to_cpu_and_answers_the_frame(self):
        persondetect.init()
        _FakeInterpreter.fail_on_coral = True
        out = persondetect.detect_targets(self._frame(), targets=("person",), min_score=0.4)
        self.assertEqual(persondetect.backend(), edgetpu.BACKEND_CPU)
        self.assertEqual(len(out), 1)
        coral = _FakeInterpreter.instances[0]
        persondetect.detect_targets(self._frame(), targets=("person",), min_score=0.4)
        self.assertEqual(coral.invokes, 1, "must not retry the Coral after it failed")


class PersonOverlayTest(unittest.TestCase):
    """Person boxes drawn on the web stream (idle watch, security, halloween), orange, apart from yellow faces."""

    def test_draws_box_and_label(self):
        bgr = np.zeros((480, 640, 3), np.uint8)
        out = persondetect.overlay_detections(bgr, [{"label": "person", "score": 0.87, "box": [100, 120, 300, 400]}])
        self.assertIs(out, bgr)
        self.assertEqual(tuple(bgr[260, 100]), (0, 140, 255))  # left edge of the box
        self.assertGreater(int(bgr[95:118, 100:200].sum()), 0, "label above the box")

    def test_no_detections_leaves_the_frame_alone(self):
        bgr = np.zeros((480, 640, 3), np.uint8)
        persondetect.overlay_detections(bgr, [])
        self.assertEqual(int(bgr.sum()), 0)


class FaceTilingTest(unittest.TestCase):
    def test_tile_origins(self):
        self.assertEqual(facedetect._tile_origins(640, 320), [0, 160, 320])
        self.assertEqual(facedetect._tile_origins(480, 240), [0, 120, 240])
        self.assertEqual(facedetect._tile_origins(500, 320), [0, 160, 180])
        self.assertEqual(facedetect._tile_origins(300, 320), [0])

    def test_suppress_merges_overlaps_and_clipped_copies(self):
        face = (90, 279, 141, 227)
        shifted = (92, 281, 143, 229)  # same face from another tile: high IoU
        clipped = (90, 279, 141, 260)  # same face cut at a tile edge: mostly inside `face`
        other = (100, 500, 160, 440)
        kept = facedetect._suppress([(0.6, clipped), (0.92, face), (0.8, shifted), (0.7, other)])
        self.assertEqual(kept, [face, other])


class FaceBackendTest(_Base):
    FACE = (90, 279, 141, 227)  # (top, right, bottom, left) in 640x480

    def setUp(self):
        super().setUp()
        self.hog_calls = 0
        test = self

        class _FaceRecognition:
            @staticmethod
            def face_locations(rgb, model="hog"):
                test.hog_calls += 1
                return [test.FACE]

        self.face_recognition = _FaceRecognition

    def _answer_from_region(self, interpreter):
        """Make the fake face model report FACE relative to whichever crop it is shown."""
        regions = iter([(0, 0, 640, 480)] + [(x, y, 320, 240) for y in (0, 120, 240) for x in (0, 160, 320)])
        top, right, bottom, left = self.FACE
        real_invoke = interpreter.invoke
        seen = []

        def invoke():
            real_invoke()
            x0, y0, w, h = next(regions)
            seen.append((x0, y0, w, h))
            it, ib, il, ir = max(top, y0), min(bottom, y0 + h), max(left, x0), min(right, x0 + w)
            if ib <= it or ir <= il:
                interpreter.result = ([[0, 0, 0, 0]], [0.0], [0.0], 0)
                return
            whole = (it, ib, il, ir) == (top, bottom, left, right)
            score = (0.31 if w == 640 else 0.92) if whole else 0.6
            box = [(it - y0) / h, (il - x0) / w, (ib - y0) / h, (ir - x0) / w]
            interpreter.result = ([box], [0.0], [score], 1)

        interpreter.invoke = invoke
        return seen

    def test_coral_finds_the_face_via_tiles(self):
        self.assertEqual(facedetect.init(), edgetpu.BACKEND_CORAL)
        seen = self._answer_from_region(_FakeInterpreter.instances[0])
        boxes = facedetect._find_faces(np.zeros((480, 640, 3), np.uint8), self.face_recognition)
        self.assertEqual(len(seen), 10, "full frame + 3x3 tiles")
        self.assertEqual(len(boxes), 1, boxes)
        for got, want in zip(boxes[0], self.FACE):
            self.assertLessEqual(abs(got - want), 1)
        self.assertEqual(self.hog_calls, 0)

    def test_cpu_setting_uses_hog(self):
        with patch.object(facedetect, "FACE_DETECT_ACCEL", facedetect.FACE_DETECT_ACCEL_CPU):
            self.assertEqual(facedetect.init(), facedetect.BACKEND_HOG)
        self.assertEqual(facedetect._find_faces(np.zeros((480, 640, 3), np.uint8), self.face_recognition), [self.FACE])
        self.assertEqual((self.hog_calls, self.tflite.delegate_loads), (1, 0))

    def test_no_coral_uses_hog(self):
        self.coral = False
        self.assertEqual(facedetect.init(), facedetect.BACKEND_HOG)

    def test_coral_raise_falls_back_to_hog(self):
        facedetect.init()
        _FakeInterpreter.fail_on_coral = True
        boxes = facedetect._find_faces(np.zeros((480, 640, 3), np.uint8), self.face_recognition)
        self.assertEqual(boxes, [self.FACE])
        self.assertEqual(facedetect.backend(), facedetect.BACKEND_HOG)

    def test_tflite_runtime_only_venv_uses_hog(self):
        self.tflite.has_delegate = False
        self.assertEqual(facedetect.init(), facedetect.BACKEND_HOG)
        self.assertEqual(self.tflite.delegate_loads, 0)


class FaceEdgeRulesTest(_Base):
    """Half faces are never recognized: dlib's fingerprint of half a face matched the wrong person
    on hardware (2026-10-16: "person_d" at 0.60 at the frame edge, "person_b" at 0.56 at the y=360 tile seam)."""

    def setUp(self):
        super().setUp()
        self.encoded = []
        test = self

        class _FaceRecognition:
            @staticmethod
            def face_encodings(rgb, boxes):
                test.encoded.append(list(boxes))
                return [np.zeros(128) for _ in boxes]

            @staticmethod
            def compare_faces(known, encoding):
                return [name == "person_a" for name in facedetect.data["names"]]

        p = patch.dict("sys.modules", {"face_recognition": _FaceRecognition})
        p.start()
        self.addCleanup(p.stop)

    def test_frame_edge_face_is_unknown_and_skips_dlib_on_the_coral(self):
        inside, clipped = (140, 219, 267, 76), (126, 638, 267, 557)
        facedetect._face_backend = edgetpu.BACKEND_CORAL
        with patch.object(facedetect, "_find_faces", lambda rgb, fr: [inside, clipped]):
            boxes, names = facedetect.detectFaces(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(boxes, [inside, clipped])
        self.assertEqual(names, ["person_a", "Unknown"])
        self.assertEqual(self.encoded[-1], [inside])

    def test_face_log_only_when_the_set_of_faces_changes(self):
        # Log only when the set changes, rather than flipping between faces every frame.
        faces = (140, 219, 267, 76)
        facedetect._face_backend = facedetect.BACKEND_HOG
        facedetect.currentname = ()
        with patch.object(facedetect, "_find_faces", lambda rgb, fr: [faces]), \
                patch.object(facedetect.logger, "info") as info:
            for _ in range(3):
                facedetect.detectFaces(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(info.call_count, 1)
        with patch.object(facedetect, "_find_faces", lambda rgb, fr: []), \
                patch.object(facedetect.logger, "info") as info:
            facedetect.detectFaces(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(info.call_count, 1, "faces leaving view is a change")

    def test_hog_path_recognizes_every_box_as_before(self):
        inside, clipped = (140, 219, 267, 76), (126, 638, 267, 557)
        facedetect._face_backend = facedetect.BACKEND_HOG
        with patch.object(facedetect, "_find_faces", lambda rgb, fr: [inside, clipped]):
            _, names = facedetect.detectFaces(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(names, ["person_a", "person_a"])
        self.assertEqual(self.encoded[-1], [inside, clipped])

    def test_native_capture_is_searched_at_the_detector_size_and_boxes_scale_back(self):
        small_box = (100, 200, 150, 120)
        seen = []
        facedetect._face_backend = facedetect.BACKEND_HOG

        def find(rgb, fr):
            seen.append(rgb.shape)
            return [small_box]
        with patch("vision.pipeline.CAMERA_DETECTOR_FACTOR", 2), \
                patch("vision.pipeline.CAMERA_CAPTURE_SIZE", (1280, 800)), \
                patch.object(facedetect, "_find_faces", find):
            boxes, names = facedetect.detectFaces(np.zeros((800, 1280, 3), np.uint8))
        self.assertEqual(seen, [(400, 640, 3)])
        self.assertEqual(boxes, [(200, 400, 300, 240)])
        self.assertEqual(names, ["person_a"])
        self.assertEqual(self.encoded[-1], [small_box])  # recognized on the image it was found on

    def test_half_face_at_an_inner_tile_edge_is_dropped_even_when_it_scores_higher(self):
        face = (270, 290, 400, 170)  # spans the y=360 bottom edge of the middle tile row

        class _Detector:
            input_hw = (320, 320)
            backend = edgetpu.BACKEND_CORAL
            regions = iter([(0, 0, 640, 480)] + [(x, y, 320, 240) for y in (0, 120, 240) for x in (0, 160, 320)])

            def run(self, image):
                x0, y0, w, h = next(self.regions)
                t, r, b, left = face
                it, ib, il, ir = max(t, y0), min(b, y0 + h), max(left, x0), min(r, x0 + w)
                if ib <= it or ir <= il:
                    return []
                whole = (it, ib, il, ir) == (t, b, left, r)
                score = 0.31 if w == 640 else (0.83 if whole else 0.96)  # half face outscores, as seen live
                return [(((it - y0) / h, (il - x0) / w, (ib - y0) / h, (ir - x0) / w), 0, score)]

        facedetect._face_detector = _Detector()
        boxes = facedetect._coral_face_boxes(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(len(boxes), 1, boxes)
        for got, want in zip(boxes[0], face):
            self.assertLessEqual(abs(got - want), 1)


class DetectorImageTest(unittest.TestCase):
    def test_capture_size_frame_is_downsampled_by_the_factor(self):
        from vision import pipeline

        with patch("vision.pipeline.CAMERA_DETECTOR_FACTOR", 2), \
                patch("vision.pipeline.CAMERA_CAPTURE_SIZE", (1280, 800)):
            small, f = pipeline.detector_image(np.zeros((800, 1280, 3), np.uint8))
            other, g = pipeline.detector_image(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual((small.shape, f), ((400, 640, 3), 2))
        self.assertEqual((other.shape, g), ((480, 640, 3), 1))

    def test_person_boxes_come_back_in_capture_pixels(self):
        class _Detector:
            input_hw = (300, 300)
            backend = edgetpu.BACKEND_CPU

            def __init__(self):
                self.shapes = []

            def run(self, img):
                self.shapes.append(img.shape)
                return [((0.25, 0.5, 0.75, 1.0), 0, 0.9)]
        det = _Detector()
        with patch("vision.pipeline.CAMERA_DETECTOR_FACTOR", 2), \
                patch("vision.pipeline.CAMERA_CAPTURE_SIZE", (1280, 800)), \
                patch.object(persondetect, "init", return_value=det), \
                patch.dict(persondetect._labels, {0: "person"}):
            out = persondetect.detect_targets(np.zeros((800, 1280, 3), np.uint8), targets=("person",), min_score=0.5)
        self.assertEqual(det.shapes, [(300, 300, 3)])
        self.assertEqual(out[0]["box"], [640, 200, 1279, 600])


class FaceTileScaleTest(unittest.TestCase):
    def test_tiles_keep_their_angular_size_at_640x400(self):
        """The OV9281's 640x400 image (fx 575.8, CAMERA_PX_SCALE 0.847) gets 271x203 tiles: 4 x 3 at half
        stride, plus the whole frame, each still covering what a 320x240 tile did at 640x480."""
        scale = 575.8 / 680.0
        tw, th = round(320 * scale), round(240 * scale)
        self.assertEqual((tw, th), (271, 203))
        self.assertEqual(facedetect._tile_origins(640, tw), [0, 135, 270, 369])
        self.assertEqual(facedetect._tile_origins(400, th), [0, 101, 197])


class _Points:
    def __init__(self, pts):
        self._pts = [types.SimpleNamespace(x=x, y=y) for x, y in pts]

    def parts(self):
        return self._pts


_FAKE_DLIB = types.SimpleNamespace(rectangle=lambda left, top, right, bottom: (left, top, right, bottom),
                                   shape_predictor=lambda path: None)


class _Embedder:
    """Stands in for FaceEmbedder: returns the queued unit vectors, or raises."""

    def __init__(self, *vectors, fail=False):
        self.vectors = list(vectors)
        self.fail = fail
        self.calls = 0

    def embed(self, aligned):
        self.calls += 1
        if self.fail:
            raise RuntimeError("USB transfer error")
        return self.vectors.pop(0)


def _unit(*v):
    v = np.array(v, np.float32)
    return v / np.linalg.norm(v)


class FaceRecognitionTest(_Base):
    """Coral recognition: MobileFaceNet embeddings, cosine distance, vote. Hardware 2026-10-16: 7.6 ms per
    face vs dlib's 535 ms, no wrong names where dlib had 10 of 32."""

    def setUp(self):
        super().setUp()
        self.dlib_encoded = []
        test = self

        class _FaceRecognition:
            @staticmethod
            def face_encodings(rgb, boxes):
                test.dlib_encoded.append(list(boxes))
                return [np.zeros(128) for _ in boxes]

            @staticmethod
            def compare_faces(known, encoding):
                return [name == "person_b" for name in facedetect.data["names"]]

        p = patch.dict("sys.modules", {"face_recognition": _FaceRecognition, "dlib": _FAKE_DLIB,
                                       "face_recognition_models": types.SimpleNamespace(
                                           pose_predictor_five_point_model_location=lambda: "sp5.dat")})
        p.start()
        self.addCleanup(p.stop)
        p = patch.object(facedetect, "align_face", lambda rgb, box, landmarks: np.zeros((112, 112, 3), np.uint8))
        p.start()
        self.addCleanup(p.stop)
        facedetect._face_backend = edgetpu.BACKEND_CORAL
        facedetect._known = (np.array(["person_a", "person_a", "person_c"]),
                             np.array([_unit(1, 0, 0), _unit(1, 0.1, 0), _unit(0, 1, 0)]))

    def _detect(self, boxes):
        with patch.object(facedetect, "_find_faces", lambda rgb, fr: boxes):
            return facedetect.detectFaces(np.zeros((480, 640, 3), np.uint8))

    def test_closest_person_within_the_cutoff_is_named(self):
        facedetect._recognizer = _Embedder(_unit(1, 0.05, 0))
        self.assertEqual(self._detect([(140, 219, 267, 76)])[1], ["person_a"])
        self.assertEqual(self.dlib_encoded, [], "dlib must not run when the Coral recognizes")

    def test_nobody_within_the_cutoff_is_unknown(self):
        facedetect._recognizer = _Embedder(_unit(0, 0, 1))
        with patch.object(facedetect, "FACE_RECOG_MAX_DIST", 0.6):
            self.assertEqual(self._detect([(140, 219, 267, 76)])[1], ["Unknown"])

    def test_frame_edge_face_is_unknown_without_embedding(self):
        facedetect._recognizer = embedder = _Embedder(_unit(0, 1, 0))
        names = self._detect([(140, 219, 267, 76), (126, 638, 267, 557)])[1]
        self.assertEqual(names, ["person_c", "Unknown"])
        self.assertEqual(embedder.calls, 1)

    def test_coral_raise_falls_back_to_dlib_for_good(self):
        facedetect._recognizer = embedder = _Embedder(fail=True)
        self.assertEqual(self._detect([(140, 219, 267, 76)])[1], ["person_b"])
        self.assertIsNone(facedetect._recognizer)
        self._detect([(140, 219, 267, 76)])
        self.assertEqual(embedder.calls, 1, "must not retry the Coral after it failed")
        self.assertEqual(len(self.dlib_encoded), 2)

    def test_init_loads_recognizer_and_enrolled_faces(self):
        facedetect._face_backend = None
        facedetect._known = None
        enrolled = Path(tempfile.mkdtemp()) / "face_embeddings.pickle"
        enrolled.write_bytes(pickle.dumps({"names": ["person_a"], "embeddings": [np.array([3.0, 4.0] + [0.0] * 510)]}))
        model = enrolled.parent / "mobilefacenet-fixture.tflite"
        model.write_bytes(b"synthetic interpreter fixture")
        self.addCleanup(lambda: __import__("shutil").rmtree(enrolled.parent))
        with patch.object(facedetect, "FACE_RECOG_ACCEL", FACE_RECOG_ACCEL_AUTO), \
                patch.object(facedetect, "RECOG_EDGETPU_MODEL_PATH", str(model)), \
                patch.object(facedetect, "FACE_EMBEDDINGS_PATH", str(enrolled)):
            self.assertEqual(facedetect.init(), edgetpu.BACKEND_CORAL)
        self.assertIsInstance(facedetect._recognizer, facedetect.FaceEmbedder)
        self.assertEqual(self.tflite.delegate_loads, 2, "face finder + recognizer")
        names, embeddings = facedetect._known
        self.assertEqual(list(names), ["person_a"])
        np.testing.assert_allclose(embeddings[0], [0.6, 0.8] + [0.0] * 510, rtol=1e-6)

    def test_missing_optional_recognizer_keeps_detection_and_dlib(self):
        facedetect._face_backend = None
        with tempfile.TemporaryDirectory() as directory:
            enrolled = Path(directory) / "face_embeddings.pickle"
            enrolled.write_bytes(pickle.dumps({"names": ["person_a"],
                                               "embeddings": [np.ones(512)]}))
            with patch.object(facedetect, "FACE_RECOG_ACCEL", FACE_RECOG_ACCEL_AUTO), \
                    patch.object(facedetect, "FACE_EMBEDDINGS_PATH", str(enrolled)), \
                    patch.object(facedetect, "RECOG_EDGETPU_MODEL_PATH", str(Path(directory) / "absent.tflite")):
                self.assertEqual(facedetect.init(), edgetpu.BACKEND_CORAL)
            self.assertIsNone(facedetect._recognizer)
            self.assertEqual(self.tflite.delegate_loads, 1, "only the face detector needs a delegate")

    def test_init_without_enrolled_faces_loads_embedder_names_from_dlib(self):
        facedetect._face_backend = None
        facedetect._known = None
        with tempfile.TemporaryDirectory() as directory:
            model = Path(directory) / "mobilefacenet-fixture.tflite"
            model.write_bytes(b"synthetic interpreter fixture")
            with patch.object(facedetect, "FACE_RECOG_ACCEL", FACE_RECOG_ACCEL_AUTO), \
                    patch.object(facedetect, "RECOG_EDGETPU_MODEL_PATH", str(model)), \
                    patch.object(facedetect, "FACE_EMBEDDINGS_PATH", "/nonexistent/face_embeddings.pickle"):
                self.assertEqual(facedetect.init(), edgetpu.BACKEND_CORAL)
        self.assertIsInstance(facedetect._recognizer, facedetect.FaceEmbedder, "follow-face's lock needs it")
        self.assertIsNone(facedetect._known)
        self.assertTrue(facedetect.has_embedder())

    def test_embeddings_without_enrollment_and_names_from_dlib(self):
        facedetect._known = None
        facedetect._recognizer = _Embedder(_unit(0, 1, 0))
        with patch.object(facedetect, "_find_faces", lambda rgb, fr: [(140, 219, 267, 76), (126, 638, 267, 557)]):
            boxes, names, embeddings = facedetect.detect_faces_embedded(np.zeros((480, 640, 3), np.uint8))
        self.assertEqual(names, ["person_b", "Unknown"])
        np.testing.assert_allclose(embeddings[0], _unit(0, 1, 0))
        self.assertIsNone(embeddings[1], "a face cut off by the frame edge gets no embedding")

    def test_cpu_setting_never_loads_the_recognizer(self):
        facedetect._face_backend = None
        facedetect.init()
        self.assertIsNone(facedetect._recognizer)
        self.assertEqual(self.tflite.delegate_loads, 1)


class FaceEmbedderTest(unittest.TestCase):
    def test_dequantizes_and_normalizes(self):
        class _Interp:
            def get_input_details(self):
                return [{"index": 0}]

            def get_output_details(self):
                return [{"index": 1, "quantization": (0.5, -2)}]

            def set_tensor(self, index, value):
                assert value.shape == (1, 112, 112, 3) and value.dtype == np.uint8

            def invoke(self):
                pass

            def get_tensor(self, index):
                return np.array([[4, 6, -2]], np.int8)  # -> (3, 4, 0) -> (0.6, 0.8, 0)

        v = facedetect.FaceEmbedder(_Interp()).embed(np.zeros((112, 112, 3), np.uint8))
        np.testing.assert_allclose(v, [0.6, 0.8, 0.0], rtol=1e-6)


class FaceAlignmentTest(unittest.TestCase):
    def test_landmark_box_shrinks_the_coral_box_to_hog_size(self):
        top, right, bottom, left = facedetect.landmark_box((100, 300, 300, 100))
        self.assertAlmostEqual(right - left, 0.571 * 200)
        self.assertAlmostEqual(bottom - top, 0.571 * 200)
        self.assertAlmostEqual((left + right) / 2, 200 - 0.013 * 200)
        self.assertAlmostEqual((top + bottom) / 2, 200 + 0.039 * 200)

    def test_eyes_land_on_the_arcface_template(self):
        # a tilted face: dots at the two eye centers (each from two "corner" landmarks), either order
        rgb = np.zeros((480, 640, 3), np.uint8)
        eye_a, eye_b = (300.0, 200.0), (380.0, 230.0)
        for x, y in (eye_a, eye_b):
            rgb[int(y) - 2:int(y) + 3, int(x) - 2:int(x) + 3] = 255

        def landmarks(img, rect):
            return _Points([(eye_b[0] + 5, eye_b[1]), (eye_b[0] - 5, eye_b[1]),
                            (eye_a[0] + 5, eye_a[1]), (eye_a[0] - 5, eye_a[1]), (340, 260)])

        with patch.dict("sys.modules", {"dlib": _FAKE_DLIB}):
            crop = facedetect.align_face(rgb, (150, 420, 300, 260), landmarks)
        self.assertEqual(crop.shape, (112, 112, 3))
        for ex, ey in facedetect.ARCFACE_EYES:
            self.assertGreater(crop[int(round(ey)), int(round(ex)), 0], 100)

    def test_enrollment_adds_low_res_copies(self):
        crop = (np.arange(112 * 112 * 3) % 251).astype(np.uint8).reshape(112, 112, 3)
        self.assertEqual(facedetect.lowres(crop, 48).shape, (112, 112, 3))
        facedetect._recognizer = _Embedder(*[_unit(1, 0, 0)] * (1 + len(facedetect.ENROLL_LOWRES_PX)))
        self.addCleanup(facedetect._disable_recognizer)
        with patch.object(facedetect, "align_face", lambda rgb, box, lm: crop):
            out = facedetect.enrollment_embeddings(np.zeros((480, 640, 3), np.uint8), (100, 300, 300, 100))
        self.assertEqual(len(out), 1 + len(facedetect.ENROLL_LOWRES_PX))


if __name__ == "__main__":
    unittest.main()
