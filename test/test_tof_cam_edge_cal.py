# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""tools/tof_cam_edge_cal.py's analyses against synthetic captures with planted values -- the same
self-test as `tof_cam_edge_cal.py selftest`, run in CI so the head-calibration tooling can't rot
between recalibrations (hardware/HEAD_CALIBRATION.md). No hardware: synthetic frames + 8x8 data."""

import importlib.util
import tempfile
import unittest
from pathlib import Path

_TOOL = Path(__file__).resolve().parents[1] / "tools" / "tof_cam_edge_cal.py"
_spec = importlib.util.spec_from_file_location("tof_cam_edge_cal", _TOOL)
assert _spec is not None and _spec.loader is not None
cal = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cal)


class SyntheticRecoveryTest(unittest.TestCase):
    def _check(self, which):
        with tempfile.TemporaryDirectory() as tmp:
            results = cal.run_selftest(which, Path(tmp))
        self.assertTrue(results)
        for name, planted, got, ok in results:
            self.assertTrue(ok, f"{which}: {name} planted {planted:+.3f}, recovered {got:+.3f}")

    def test_post_sweep_recovers_the_8x8_camera_alignment(self):
        self._check("post")

    def test_edge_tilt_sweep_recovers_the_8x8_pitch_offset(self):
        self._check("tilt")

    def test_wall_sweeps_recover_the_head_kinematics(self):
        self._check("wall")


if __name__ == "__main__":
    unittest.main()
