# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Documentation/BALANCE_PLAN.md Phase 2: forward_clearance_cm() shares detect_forward_overhead_hazard's
projection (zone_to_robot_xyz) but reports the actual minimum forward distance instead of a
boolean against one fixed threshold, so the approach governor can taper continuously. These tests
pin that the two detectors agree with each other, not just with themselves -- if they ever drift
apart, the governor and the overhead hazard gate would disagree about the same physical obstacle.
"""

from __future__ import annotations

import unittest

from config import (
    SCAN_OVERHEAD_HALF_WIDTH_CM,
    SCAN_OVERHEAD_MAX_HEIGHT_CM,
    SCAN_OVERHEAD_MIN_HEIGHT_CM,
    SCAN_OVERHEAD_STOP_DISTANCE_CM,
    VL53L5CX_ZONE_FOV_DEG,
)
from mapping.sweep import detect_forward_overhead_hazard, forward_clearance_cm, zone_to_robot_xyz

VALID_STATUS = 5
INVALID_STATUS = 0
BORESIGHT_ROW = 4  # rows 0-7; straddles boresight, matching test_sensor_tilt.py's convention
CENTRE_COL = 4


def _level_tilt_deg(row: int) -> float:
    """tilt_sensor_deg that cancels `row`'s own vertical zone offset, holding z ~constant with
    range. Without this, a boresight-ish row still has a small non-zero elevation angle
    ((row - 3.5) * VL53L5CX_ZONE_FOV_DEG), and z = height + range*sin(angle) then drifts OUT of
    the height band at long range purely from that leftover angle -- a real property of the
    projection, not a bug, but it means a fixed tilt_sensor_deg=0.0 only keeps z in-band near the
    range it was picked for. Levelling the exact row under test decouples "is this hit far enough
    to test the no-stop-distance-bound claim" from "does it happen to still be in the height band
    at that particular range."
    """
    return -(row - 3.5) * float(VL53L5CX_ZONE_FOV_DEG)


def _frame(hits: dict) -> dict:
    """A 64-zone distance_array with only the given {(row, col): range_mm} zones valid."""
    distances = [0] * 64
    statuses = [INVALID_STATUS] * 64
    for (row, col), range_mm in hits.items():
        idx = row * 8 + col
        distances[idx] = range_mm
        statuses[idx] = VALID_STATUS
    return {"distance_mm": distances, "target_status": statuses}


class TestForwardClearanceCm(unittest.TestCase):
    def test_no_frame_returns_none(self):
        min_x, info = forward_clearance_cm(
            None,
            min_height_cm=SCAN_OVERHEAD_MIN_HEIGHT_CM,
            max_height_cm=SCAN_OVERHEAD_MAX_HEIGHT_CM,
            half_width_cm=SCAN_OVERHEAD_HALF_WIDTH_CM,
        )
        self.assertIsNone(min_x)
        self.assertEqual(info["reason"], "no-frame")

    def test_all_invalid_zones_returns_none(self):
        min_x, info = forward_clearance_cm(
            _frame({}),
            min_height_cm=SCAN_OVERHEAD_MIN_HEIGHT_CM,
            max_height_cm=SCAN_OVERHEAD_MAX_HEIGHT_CM,
            half_width_cm=SCAN_OVERHEAD_HALF_WIDTH_CM,
        )
        self.assertIsNone(min_x)
        self.assertEqual(info["zone_count"], 0)

    def test_single_boresight_hit_reports_its_own_projected_x(self):
        """A single zone in the collision band reports exactly the x zone_to_robot_xyz gives it --
        no independent re-derivation of the geometry, this pins agreement with that function."""
        range_mm = 400.0
        tilt = _level_tilt_deg(BORESIGHT_ROW)
        xyz = zone_to_robot_xyz(BORESIGHT_ROW, CENTRE_COL, range_mm, 90.0, tilt_sensor_deg=tilt)
        self.assertIsNotNone(xyz)
        x, y, z = xyz
        self.assertTrue(
            SCAN_OVERHEAD_MIN_HEIGHT_CM <= z <= SCAN_OVERHEAD_MAX_HEIGHT_CM,
            f"pick a range_mm whose z={z} lands inside the band",
        )

        min_x, info = forward_clearance_cm(
            _frame({(BORESIGHT_ROW, CENTRE_COL): range_mm}),
            pan_deg=90.0,
            tilt_sensor_deg=tilt,
            min_height_cm=SCAN_OVERHEAD_MIN_HEIGHT_CM,
            max_height_cm=SCAN_OVERHEAD_MAX_HEIGHT_CM,
            half_width_cm=SCAN_OVERHEAD_HALF_WIDTH_CM,
        )
        self.assertAlmostEqual(min_x, round(x, 1))
        self.assertEqual(info["zone_count"], 1)

    def test_hit_outside_the_height_band_is_excluded(self):
        """A high overhead hit (ceiling-height) is not a forward-clearance obstacle."""
        # Row 7 (top of FoV) at a long range with the sensor level projects well above
        # SCAN_OVERHEAD_MAX_HEIGHT_CM.
        min_x, info = forward_clearance_cm(
            _frame({(7, CENTRE_COL): 3000.0}),
            pan_deg=90.0,
            tilt_sensor_deg=0.0,
            min_height_cm=SCAN_OVERHEAD_MIN_HEIGHT_CM,
            max_height_cm=SCAN_OVERHEAD_MAX_HEIGHT_CM,
            half_width_cm=SCAN_OVERHEAD_HALF_WIDTH_CM,
        )
        self.assertIsNone(min_x)
        self.assertEqual(info["zone_count"], 0)

    def test_no_stop_distance_bound_unlike_the_hazard_detector(self):
        """The whole point of dropping stop_distance_cm: a hit far past SCAN_OVERHEAD_STOP_DISTANCE_CM
        (which detect_forward_overhead_hazard would call clear) is still reported here, so a caller
        can taper against it instead of only reacting once it's within the hard-gate distance."""
        far_range_mm = 2000.0
        tilt = _level_tilt_deg(BORESIGHT_ROW)
        xyz = zone_to_robot_xyz(BORESIGHT_ROW, CENTRE_COL, far_range_mm, 90.0, tilt_sensor_deg=tilt)
        self.assertIsNotNone(xyz)
        far_x, _far_y, far_z = xyz
        self.assertGreater(far_x, float(SCAN_OVERHEAD_STOP_DISTANCE_CM))
        self.assertTrue(SCAN_OVERHEAD_MIN_HEIGHT_CM <= far_z <= SCAN_OVERHEAD_MAX_HEIGHT_CM)

        min_x, _info = forward_clearance_cm(
            _frame({(BORESIGHT_ROW, CENTRE_COL): far_range_mm}),
            pan_deg=90.0,
            tilt_sensor_deg=tilt,
            min_height_cm=SCAN_OVERHEAD_MIN_HEIGHT_CM,
            max_height_cm=SCAN_OVERHEAD_MAX_HEIGHT_CM,
            half_width_cm=SCAN_OVERHEAD_HALF_WIDTH_CM,
        )
        self.assertAlmostEqual(min_x, round(far_x, 1))

        # The SAME frame, run through the boolean hazard detector at that hard-gate distance, is
        # NOT a hazard -- confirming this is genuinely "beyond the hard gate", not a test artifact.
        hazard, _hz_info = detect_forward_overhead_hazard(
            _frame({(BORESIGHT_ROW, CENTRE_COL): far_range_mm}),
            pan_deg=90.0,
            tilt_sensor_deg=tilt,
            stop_distance_cm=float(SCAN_OVERHEAD_STOP_DISTANCE_CM),
            min_height_cm=SCAN_OVERHEAD_MIN_HEIGHT_CM,
            max_height_cm=SCAN_OVERHEAD_MAX_HEIGHT_CM,
            half_width_cm=SCAN_OVERHEAD_HALF_WIDTH_CM,
            min_zones=1,
        )
        self.assertFalse(hazard)

    def test_reports_the_nearest_of_several_hits(self):
        # far_mm's column is one zone off boresight, so its lateral sweep grows with range too --
        # 700 (not 900) keeps it inside SCAN_OVERHEAD_HALF_WIDTH_CM so it's excluded by neither
        # bound, only out-ranked by the nearer hit.
        near_mm, far_mm = 400.0, 700.0
        tilt = _level_tilt_deg(BORESIGHT_ROW)
        min_x, info = forward_clearance_cm(
            _frame({(BORESIGHT_ROW, CENTRE_COL): near_mm, (BORESIGHT_ROW, CENTRE_COL + 1): far_mm}),
            pan_deg=90.0,
            tilt_sensor_deg=tilt,
            min_height_cm=SCAN_OVERHEAD_MIN_HEIGHT_CM,
            max_height_cm=SCAN_OVERHEAD_MAX_HEIGHT_CM,
            half_width_cm=SCAN_OVERHEAD_HALF_WIDTH_CM,
        )
        near_x = zone_to_robot_xyz(BORESIGHT_ROW, CENTRE_COL, near_mm, 90.0, tilt_sensor_deg=tilt)[0]
        self.assertAlmostEqual(min_x, round(near_x, 1))
        self.assertEqual(info["zone_count"], 2)


if __name__ == "__main__":
    unittest.main()
