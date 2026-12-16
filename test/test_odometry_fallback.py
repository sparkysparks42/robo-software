# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Pins the 2026-08-06 fix for a map-pose double-count in apply_measured_motion_odometry.

Root cause: MappingWorker.flush_motion_estimate (mapping/runtime.py) drains the motion
estimator's "mapping" consumer AND applies whatever it reads to the map pose as a side effect.
A background thread on the same MappingWorker drains that identical consumer on its own
periodic tick. The two share one cursor by construction, so between them nothing is ever lost --
whichever runs first gets the delta and applies it, the other legitimately reads zero.

The bug: the fallback below could not tell "zero because the background thread just won the
race" from "zero because nothing happened", and applied an INDEPENDENT fallback_inches on top of
whatever the background thread had already applied moments earlier -- doubling a real move's
distance on the map. Reproduced live with a plain `robo drive 50`: the background thread's
incremental ticks had already carried ~42in of the pose delta during the drive, then the fallback
added the full ~49in measured distance again.

Fix: only trust the fallback when there is no racing background consumer to be fooled by, i.e.
only for a mapper that lacks flush_motion_estimate. See navigation/runtime.py for the full note.
"""

import unittest

from navigation.runtime import apply_measured_motion_odometry


class _ZeroOdomMappingWorker:
    """Stands in for MappingWorker: has flush_motion_estimate, which (correctly) reads zero
    because a background thread already applied this move's delta -- not because nothing moved."""

    def __init__(self):
        self.apply_calls = []
        self.saved = False

    def flush_motion_estimate(self, mode_label="mapping"):
        return {"travel_inches": 0.0, "heading_delta_deg": 0.0, "odom_applied": False}

    def apply_odometry_delta_inches(self, inches, heading_delta_deg=0.0):
        self.apply_calls.append((inches, heading_delta_deg))

    def save(self):
        self.saved = True


class _BareMapper:
    """No flush_motion_estimate -- a legacy/simple mapper with no racing background consumer,
    where the fallback is the only path and must still work."""

    def __init__(self):
        self.apply_calls = []
        self.saved = False

    def apply_odometry_delta_inches(self, inches, heading_delta_deg=0.0):
        self.apply_calls.append((inches, heading_delta_deg))

    def save(self):
        self.saved = True


class ApplyMeasuredMotionOdometryTest(unittest.TestCase):
    def test_fallback_is_not_applied_when_mapper_has_background_flush(self):
        """The double-count fix: a MappingWorker-style mapper must never get the fallback, even
        when flush_motion_estimate reads zero and a nonzero fallback is offered."""
        mapper = _ZeroOdomMappingWorker()
        apply_measured_motion_odometry(
            "primitive-drive",
            mapper,
            imuReader=None,
            encoderTracker=None,
            fallback_inches=49.351,
            fallback_heading_deg=0.0,
        )
        self.assertEqual(mapper.apply_calls, [], "fallback must not double-apply on top of the background thread")
        self.assertTrue(mapper.saved)

    def test_fallback_still_applies_for_a_mapper_without_background_flush(self):
        """Bare mapper, no racing consumer -- the fallback is the only path and must still work,
        or a legacy/simple mapper would silently lose every primitive's odometry."""
        mapper = _BareMapper()
        apply_measured_motion_odometry(
            "primitive-drive",
            mapper,
            imuReader=None,
            encoderTracker=None,
            fallback_inches=49.351,
            fallback_heading_deg=1.5,
        )
        self.assertEqual(mapper.apply_calls, [(49.351, 1.5)])
        self.assertTrue(mapper.saved)


if __name__ == "__main__":
    unittest.main(verbosity=2)
