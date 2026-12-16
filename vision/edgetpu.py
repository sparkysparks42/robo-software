# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Shared Coral USB Edge TPU plumbing for the TFLite detectors (persondetect, facedetect): SSDs and grid models.

One Coral can serve several interpreters in the same process (the person and face models take
turns; each switch re-streams weights, ~20 ms on robot1), but only one PROCESS can open it. Unplugging
it mid-inference makes libedgetpu abort() the process -- no Python exception
(Documentation/plan-archive/CORAL_PLAN.md). Opening it from a second process takes it over and aborts
the first, so nothing outside the vision process may probe it while the robot runs.

A Coral that hangs stays enumerated while every delegate load fails; load_coral then power-cycles the
USB ports (power_cycle_coral) and retries once.
"""

import os
import subprocess
from pathlib import Path
from time import monotonic, perf_counter, sleep, time
from typing import Any

from config import (
    CORAL_EXPECTED,
    CORAL_POWER_CYCLE_COOLDOWN_S,
    CORAL_USB_POWER_CYCLE,
    CORAL_USB_POWER_HUB,
)
from robot_logging import get_logger

logger = get_logger("vision/edgetpu")

EDGETPU_LIBRARY = "libedgetpu.so.1"
# Coral USB Accelerator: 1a6e:089a until libedgetpu uploads its firmware, 18d1:9302 after.
CORAL_BOOT_ID = ("1a6e", "089a")
CORAL_USB_IDS = frozenset({CORAL_BOOT_ID, ("18d1", "9302")})
USB_DEVICES_DIR = Path("/sys/bus/usb/devices")
UHUBCTL = "/usr/sbin/uhubctl"
# Last power cycle's time (mtime), shared by every vision process this boot.
POWER_CYCLE_STAMP = Path(os.environ.get("XDG_RUNTIME_DIR") or "/tmp") / "robot-coral-power-cycle"
POWER_CYCLE_OFF_S = 3
REENUMERATE_TIMEOUT_S = 15.0

BACKEND_CORAL = "coral"
BACKEND_CPU = "cpu"

# TFLite_Detection_PostProcess output tensors, by the suffix of their name. Positional order is NOT
# reliable across models, so always look them up by name.
_SSD_OUTPUTS = {"": "boxes", "1": "classes", "2": "scores", "3": "count"}


def tflite():
    """(Interpreter, load_delegate or None). Deferred so importing a detector needs no TFLite.

    Only ai_edge_litert gets a delegate: the Edge TPU driver is built against TF 2.19.1, the
    version ai-edge-litert 2.0.2 ships, and loading it into tflite_runtime 2.14 risks a crash
    rather than a clean error. A venv without ai-edge-litert therefore always runs on the CPU.
    """
    try:
        from ai_edge_litert.interpreter import Interpreter, load_delegate
        return Interpreter, load_delegate
    except ImportError:
        pass
    try:
        from tflite_runtime.interpreter import Interpreter
        return Interpreter, None
    except ImportError:
        pass
    try:
        from tensorflow.lite.python.interpreter import Interpreter
    except ImportError:
        from tensorflow.lite import Interpreter  # type: ignore
    return Interpreter, None


def coral_ids(usb_devices_dir=USB_DEVICES_DIR):
    """The Coral (vendor, product) IDs enumerated on USB right now."""
    try:
        devices = list(usb_devices_dir.iterdir())
    except OSError:
        return set()
    found = set()
    for dev in devices:
        try:
            ids = ((dev / "idVendor").read_text().strip(), (dev / "idProduct").read_text().strip())
        except OSError:
            continue
        if ids in CORAL_USB_IDS:
            found.add(ids)
    return found


def coral_present(usb_devices_dir=USB_DEVICES_DIR):
    """True when a Coral USB Accelerator is enumerated, in either its pre- or post-firmware ID."""
    return bool(coral_ids(usb_devices_dir))


def power_cycle_coral(label, why, stamp=POWER_CYCLE_STAMP, run=subprocess.run, usb_devices_dir=USB_DEVICES_DIR):
    """Cut and restore USB power so a hung Coral boots fresh. True when the cycle ran and a Coral came back.

    Rate-limited across processes by `stamp`. A Coral that really lost power comes back with its boot
    ID (1a6e:089a, no firmware); the stale post-firmware entry can linger in sysfs until then.
    """
    if not CORAL_USB_POWER_CYCLE:
        return False
    try:
        since = time() - stamp.stat().st_mtime
    except OSError:
        since = None
    if since is not None and since < CORAL_POWER_CYCLE_COOLDOWN_S:
        logger.warning("%s: Coral %s; last USB power cycle %.0fs ago, not cycling again yet", label, why, since)
        return False
    try:
        stamp.touch()
    except OSError as exc:
        logger.warning("%s: cannot write %s (%s); power-cycling anyway", label, stamp, exc)
    logger.warning(
        "%s: Coral %s -- power-cycling USB hub %s (every USB device drops for ~%ds)",
        label, why, CORAL_USB_POWER_HUB, POWER_CYCLE_OFF_S,
    )
    cmd = ["sudo", "-n", UHUBCTL, "-l", CORAL_USB_POWER_HUB, "-a", "cycle", "-d", str(POWER_CYCLE_OFF_S)]
    try:
        result = run(cmd, capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired) as exc:
        logger.error("%s: Coral USB power cycle failed: %s", label, exc)
        return False
    if result.returncode != 0:
        logger.error(
            "%s: Coral USB power cycle failed (exit %s): %s",
            label, result.returncode, (result.stderr or result.stdout or "").strip()[-300:],
        )
        return False
    deadline = monotonic() + REENUMERATE_TIMEOUT_S
    while CORAL_BOOT_ID not in coral_ids(usb_devices_dir) and monotonic() < deadline:
        sleep(0.25)
    if coral_present(usb_devices_dir):
        return True
    logger.error("%s: no Coral on USB %.0fs after the power cycle", label, REENUMERATE_TIMEOUT_S)
    return False


def _open_coral(Interpreter, load_delegate, edgetpu_model_path):
    """(interpreter, None) or (None, the error as one line: libedgetpu's end in a newline, which splits the log)."""
    try:
        interpreter = Interpreter(
            model_path=str(edgetpu_model_path), experimental_delegates=[load_delegate(EDGETPU_LIBRARY)]
        )
        interpreter.allocate_tensors()
        return interpreter, None
    except Exception as exc:  # missing driver, device busy in another process, USB error, ...
        return None, " ".join(str(exc).split()) or type(exc).__name__


def load_coral(edgetpu_model_path, label):
    """(interpreter, reason) on the Coral, or (None, reason) when it can't be used. Logs why not.

    A Coral that fails to load (or, with CORAL_EXPECTED, is missing) gets one USB power cycle and retry.
    """
    if not coral_present():
        if not (CORAL_EXPECTED and power_cycle_coral(label, "is not on USB")):
            return None, "no Coral on USB"
        logger.warning("%s: Coral back on USB after the power cycle", label)
    Interpreter, load_delegate = tflite()
    if load_delegate is None:
        logger.warning("%s: Coral present but ai-edge-litert is not installed -- not using it", label)
        return None, "Coral fallback"
    if not Path(edgetpu_model_path).exists():
        logger.warning("%s: Coral present but %s is missing -- not using it", label, edgetpu_model_path)
        return None, "Coral fallback"
    interpreter, exc = _open_coral(Interpreter, load_delegate, edgetpu_model_path)
    if interpreter is None and power_cycle_coral(label, f"is unusable ({exc})"):
        interpreter, exc = _open_coral(Interpreter, load_delegate, edgetpu_model_path)
        if interpreter is not None:
            logger.warning("%s: Coral recovered after the USB power cycle", label)
        else:
            logger.error("%s: Coral still unusable after the USB power cycle (%s)", label, exc)
    if interpreter is None:
        logger.warning("%s: Coral present but unusable (%s) -- not using it", label, exc)
        return None, "Coral fallback"
    return interpreter, "Coral detected"


def load_cpu(model_path):
    interpreter = tflite()[0](model_path=str(model_path))
    interpreter.allocate_tensors()
    return interpreter


class SsdDetector:
    """One TFLite_Detection_PostProcess SSD model; run() returns normalized (box, class, score)."""

    def __init__(self, interpreter: Any, backend: str):
        self.interpreter = interpreter
        self.backend = backend
        inp = interpreter.get_input_details()[0]
        self.input_index = inp["index"]
        self.input_hw = (int(inp["shape"][1]), int(inp["shape"][2]))
        self.input_float = inp["dtype"].__name__ == "float32"
        names = {}
        for d in interpreter.get_output_details():
            suffix = d["name"].rsplit(":", 1)[1] if ":" in d["name"] else ""
            names[_SSD_OUTPUTS.get(suffix, d["name"])] = d["index"]
        if not all(k in names for k in ("boxes", "classes", "scores", "count")):
            # Not named like TFLite_Detection_PostProcess: fall back to the common positional order.
            out = interpreter.get_output_details()
            names = {k: out[i]["index"] for i, k in enumerate(("boxes", "classes", "scores", "count"))}
        self.outputs = names

    def run(self, image_rgb_resized):
        """image already at input_hw, uint8 RGB HxWx3. Returns [(y1,x1,y2,x2 normalized), class_id, score]."""
        import numpy as np

        x = image_rgb_resized
        if self.input_float:
            x = (x.astype(np.float32) - 127.5) / 127.5
        else:
            x = x.astype(np.uint8)
        it = self.interpreter
        it.set_tensor(self.input_index, np.expand_dims(x, axis=0))
        it.invoke()
        boxes = it.get_tensor(self.outputs["boxes"])[0]
        classes = it.get_tensor(self.outputs["classes"])[0]
        scores = it.get_tensor(self.outputs["scores"])[0]
        count = min(int(it.get_tensor(self.outputs["count"])[0]), len(scores))
        # Entries past `count` are stale leftovers from earlier invokes -- never read them.
        return [(tuple(float(v) for v in boxes[i]), int(classes[i]), float(scores[i])) for i in range(count)]


class GridDetector:
    """A split-head grid model (YOLOX, YuNet); run() returns its dequantized output maps for vision/grid_decode.py."""

    def __init__(self, interpreter: Any, backend: str):
        self.interpreter = interpreter
        self.backend = backend
        inp = interpreter.get_input_details()[0]
        self.input_index = inp["index"]
        self.input_hw = (int(inp["shape"][1]), int(inp["shape"][2]))
        self.input_dtype = inp["dtype"]

    def run(self, image):
        """image already at input_hw, uint8 HxWx3 in the model's channel order."""
        import numpy as np

        from vision.grid_decode import dequantize

        self.interpreter.set_tensor(self.input_index, np.expand_dims(image, axis=0).astype(self.input_dtype))
        self.interpreter.invoke()
        return dequantize(self.interpreter)


def timed_log(label, backend, reason, t0):
    logger.info("%s: backend=%s (%s) init=%.0fms", label, backend, reason, (perf_counter() - t0) * 1000.0)
