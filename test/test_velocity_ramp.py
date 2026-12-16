# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The accel ramp must survive an autonomous re-issue of the same velocity.

Regression cover for the 2026-08-01 hardware finding that roam drive was pinned near
VELOCITY_RAMP_DRIVE_MIN_SPEED no matter what speed the behavior asked for.

A continuously steering behavior (then the roam loop, now the tag approach and line follow) re-issues
an identical OPEN-ENDED velocity (`ttl_sec=None`) every loop pass, ~10 Hz. Those re-issues do not
match `_is_velocity_renewal` (which is gated on `ttl_sec`), so they fell through to
`_activate_command`, which reset `_velocity_ramp_started_ts`. The ramp therefore restarted every
~100 ms and never climbed:

    effective PWM = floor + (loop_period / ramp_sec) * (requested - floor)
                  = 0.4 + (0.1 / 0.5) * (1.0 - 0.4)
                  = 0.52

Measured on hardware: median 2.73 in/s at SCAN_FORWARD_SPEED=0.6 and 2.79 in/s at 1.0 -- the
constant barely mattered, while p90/max did rise (the "sporadic bursts" were loop passes that ran
long enough for the ramp to climb).

Read as TEXT, never imported -- `navigation.controller` pulls gpiozero/envoy and cannot load on a
dev box, the same constraint documented in `test/test_hazard.py`.
"""

import os
import unittest


class TestVelocityRampSurvivesReissue(unittest.TestCase):
    def _source(self, relative_path):
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), relative_path)
        with open(path, "r", encoding="utf-8") as handle:
            return handle.read()

    def _drain_body(self):
        source = self._source(os.path.join("navigation", "controller.py"))
        return source.split("def _drain_command_queue", 1)[1].split("\n    def ", 1)[0]

    def test_identical_reissue_carries_the_ramp_mark(self):
        """Without this the ramp restarts every loop pass and roam drive never leaves its floor."""
        body = self._drain_body()
        self.assertIn("_is_same_velocity", body, "the ramp-carry check was removed")
        self.assertIn(
            "_velocity_ramp_started_ts",
            body,
            "the ramp mark is no longer carried across an identical re-issue",
        )

    def test_carry_is_not_gated_on_ttl_sec(self):
        """The bug WAS a ttl_sec gate. `_is_velocity_renewal` is gated on it by design (it answers a
        lease question); the ramp carry must not be, or autonomous callers -- which always pass
        ttl_sec=None -- fall straight back into the trap."""
        source = self._source(os.path.join("navigation", "controller.py"))
        body = source.split("def _is_same_velocity", 1)[1].split("\n    def ", 1)[0]
        # Strip the docstring -- it *discusses* ttl_sec on purpose; only the code must not use it.
        code = body.split('"""', 2)[-1]
        self.assertNotIn("ttl_sec", code, "_is_same_velocity must ignore ttl_sec")
        for key in ("left", "right", "safety"):
            self.assertIn(key, code)

    def test_a_real_stop_still_gets_a_fresh_ramp(self):
        """The anti-jerk purpose of the ramp depends on a genuine launch restarting it. A stop clears
        _active_command, so the carry cannot trigger -- keep the carry conditional on there being an
        active command to compare against."""
        body = self._drain_body()
        self.assertIn("if self._active_command is not None and (\n                self._is_same_velocity", body)

    def test_opt_in_re_steer_also_carries_the_ramp(self):
        """A follower (behaviors/follow_me.py) changes its track ratio every camera frame; without the
        steer carry the ramp restarted on each change and pinned it near the floor (2026-10-27). The
        carry is opt-in (`steer`) and limited to one kind of motion, so a launch from a stop or a
        forward/spin switch still ramps afresh."""
        body = self._drain_body()
        self.assertIn("self._is_steer_update(self._active_command, newest_nonblocking)", body)
        source = self._source(os.path.join("navigation", "controller.py"))
        steer = source.split("def _is_steer_update", 1)[1].split("\n    def ", 1)[0]
        code = steer.split('"""', 2)[-1]
        self.assertIn('command.params.get("steer")', code)
        self.assertIn("motion_kind(command.params)", code)
        self.assertIn('kind != "still"', code)

    def test_ramp_scale_still_keyed_off_its_own_mark(self):
        """_velocity_ramp_scale must not be re-keyed to _active_started_ts, which every TTL keepalive
        resets -- that is the original trap its own docstring warns about."""
        source = self._source(os.path.join("navigation", "controller.py"))
        body = source.split("def _velocity_ramp_scale", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("self._velocity_ramp_started_ts", body)
        self.assertNotIn("self._active_started_ts", body)


if __name__ == "__main__":
    unittest.main()
