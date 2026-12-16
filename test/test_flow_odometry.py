# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Optical flow odometry: counts -> robot-centre displacement (mapping/flow_odometry.py) and the motion
estimator's travel source (encoders vs flow). No hardware.

The robot must run exactly as before when the flow sensor is off, missing or giving bad data: the
estimator's output then carries no flow keys and its travel is the encoders'."""

import math
import unittest
from types import SimpleNamespace
from unittest import mock

import config
from mapping import motion_estimator
from mapping.flow_odometry import FlowOdometry
from mapping.motion_estimator import MotionEstimator

RAD = 0.02
HEIGHT = 5.0
CM_PER_COUNT = RAD * HEIGHT  # 0.1 cm


def flow(dx=0, dy=0, *, ts=100.0, squal=100, surface_ok=True, yaw=0.0):
    return {"ts": ts, "dx": dx, "dy": dy, "squal": squal, "surface_ok": surface_ok, "gyro_yaw_rad": yaw}


def enc(left_in, right_in):
    return {"left_inches": left_in, "right_inches": right_in, "avg_inches": (left_in + right_in) / 2.0,
            "left_ticks": int(left_in * 100) + 1, "right_ticks": int(right_in * 100) + 1}


class FlowOdometryTest(unittest.TestCase):
    def odo(self, **kw):
        args = dict(rad_per_count=RAD, height_cm=HEIGHT)
        args.update(kw)
        return FlowOdometry(**args)

    def test_counts_scale_to_cm_on_mapped_axes(self):
        o = self.odo(axis_forward=("dy", -1.0), axis_left=("dx", 1.0))
        fwd, left = o.displacement_cm(flow(dx=10, dy=-20))
        self.assertAlmostEqual(fwd, 20 * CM_PER_COUNT)
        self.assertAlmostEqual(left, 10 * CM_PER_COUNT)

    def test_scale_multiplies(self):
        fwd, _ = self.odo(scale=1.5).displacement_cm(flow(dx=10))
        self.assertAlmostEqual(fwd, 15 * CM_PER_COUNT)

    def test_mount_yaw_rotates_straight_travel_back_onto_forward(self):
        """A sensor turned 2 deg on its mount reads straight travel 2 deg to the left; that is rotated back."""
        yaw = math.radians(2.0)
        fwd, left = self.odo(mount_yaw_deg=2.0).displacement_cm(flow(dx=100 * math.cos(yaw), dy=100 * math.sin(yaw)))
        self.assertAlmostEqual(fwd, 100 * CM_PER_COUNT)
        self.assertAlmostEqual(left, 0.0, places=9)

    def test_spin_in_place_off_centre_is_not_travel(self):
        """A sensor 10 cm ahead of the spin centre sweeps sideways yaw * 10 cm during a turn."""
        yaw = math.radians(5.0)
        sideways_counts = yaw * 10.0 / CM_PER_COUNT
        o = self.odo(offset_forward_cm=10.0)
        fwd, left = o.displacement_cm(flow(dy=sideways_counts, yaw=yaw))
        self.assertAlmostEqual(fwd, 0.0, places=9)
        self.assertAlmostEqual(left, 0.0, places=9)

    def test_untrusted_samples(self):
        o = self.odo(min_squal=50, resume_squal=60)
        self.assertIsNone(o.displacement_cm(flow(dx=5, squal=59)))  # starts untrusted: needs resume_squal
        self.assertIsNotNone(o.displacement_cm(flow(dx=5, squal=60)))
        self.assertIsNone(o.displacement_cm(flow(dx=5, surface_ok=False)))
        self.assertIsNotNone(o.displacement_cm(flow(dx=5, squal=100)))

    def test_squal_hysteresis(self):
        """Trust ends below min_squal and returns only at resume_squal: squal hovering in between holds it."""
        o = self.odo(min_squal=50, resume_squal=60)
        trusted = [o.trusted(flow(squal=q)) for q in (70, 55, 50, 49, 55, 59, 60, 51)]
        self.assertEqual(trusted, [True, True, True, False, False, False, True, True])

    def test_resume_below_min_is_rejected(self):
        with self.assertRaises(ValueError):
            self.odo(min_squal=50, resume_squal=40)

    def test_bad_settings_are_rejected(self):
        for kw in ({"axis_forward": ("dz", 1.0)}, {"axis_forward": ("dx", 2.0)},
                   {"axis_forward": ("dx", 1.0), "axis_left": ("dx", -1.0)}, {"height_cm": 0.0}):
            with self.assertRaises(ValueError):
                self.odo(**kw)

    def test_from_config_defaults_build(self):
        self.assertIsInstance(FlowOdometry.from_config(config), FlowOdometry)


class FakeHub:
    """optical_flow_since() over a list, as NativeSensorHubProxy over the daemon's ring."""

    def __init__(self):
        self.ring = []
        self.lost = 0

    def optical_flow_since(self, cursor):
        newest = len(self.ring)
        if cursor >= newest:
            return [], newest, 0
        lost, self.lost = self.lost, 0
        return self.ring[cursor:], newest, lost

    def latest_optical_flow(self):
        return self.ring[-1] if self.ring else None


class EstimatorFlowTest(unittest.TestCase):
    def setUp(self):
        self.hub = FakeHub()
        self.now = mock.patch.object(motion_estimator, "monotonic", return_value=100.0)
        self.now.start()
        self.addCleanup(self.now.stop)

    def estimator(self, *, for_travel):
        est = MotionEstimator(
            None,
            encoder_track_width_cm=15.24,
            flow_odometry=FlowOdometry(rad_per_count=RAD, height_cm=HEIGHT),
            flow_for_travel=for_travel,
            flow_max_age_sec=0.1,
        )
        est.consume_motion_delta(consumer="t")
        est._ingest_encoder(enc(0.0, 0.0))
        return est

    def poll_flow(self, est):
        got = est._read_flow(self.hub)
        if got is not None:
            est._ingest_flow(*got)

    def drive(self, est, *, enc_in, flow_counts, **flow_kw):
        """One poll: flow first (as _poll_once), then the encoder."""
        self.hub.ring.append(flow(dx=flow_counts, **flow_kw))
        self.poll_flow(est)
        prev = est._last_encoder_sample
        est._ingest_encoder(enc(prev["left_inches"] + enc_in, prev["right_inches"] + enc_in))

    def test_no_flow_stream_changes_nothing(self):
        est = self.estimator(for_travel=True)
        self.poll_flow(est)  # nothing ever published
        est._ingest_encoder(enc(1.0, 1.0))
        out = est.consume_motion_delta(consumer="t")
        self.assertAlmostEqual(out["travel_inches"], 1.0)
        self.assertNotIn("flow_ok", out)
        self.assertNotIn("travel_source", out)

    def test_hub_without_flow_is_encoders_only(self):
        est = self.estimator(for_travel=True)
        self.assertIsNone(est._read_flow(SimpleNamespace()))

    def test_flow_reported_beside_encoders_when_not_used(self):
        est = self.estimator(for_travel=False)
        self.poll_flow(est)  # cursor at "now"
        self.drive(est, enc_in=1.0, flow_counts=0.8 * 2.54 / CM_PER_COUNT)  # 0.8 in over the floor: slip
        out = est.consume_motion_delta(consumer="t")
        self.assertAlmostEqual(out["travel_inches"], 1.0)
        self.assertAlmostEqual(out["encoder_travel_inches"], 1.0)
        self.assertAlmostEqual(out["flow_travel_inches"], 0.8)
        self.assertTrue(out["flow_ok"])
        self.assertEqual(out["travel_source"], "enc")

    def test_flow_carries_travel_when_enabled_and_good(self):
        est = self.estimator(for_travel=True)
        self.poll_flow(est)
        self.drive(est, enc_in=1.0, flow_counts=0.8 * 2.54 / CM_PER_COUNT)
        out = est.consume_motion_delta(consumer="t")
        self.assertAlmostEqual(out["travel_inches"], 0.8)
        self.assertEqual(out["travel_source"], "flow")

    def test_sideways_travel_reaches_the_pose_only_while_flow_carries_travel(self):
        side = 0.5 * 2.54 / CM_PER_COUNT  # 0.5 in to the left
        for for_travel, want in ((True, 0.5), (False, 0.0)):
            est = self.estimator(for_travel=for_travel)
            self.poll_flow(est)
            self.hub.ring.append(flow(dy=side))
            self.poll_flow(est)
            out = est.consume_motion_delta(consumer="t")
            self.assertAlmostEqual(out["lateral_inches"], want)
            self.assertAlmostEqual(out["flow_lateral_inches"], 0.5)

    def test_bad_surface_falls_back_to_encoders(self):
        est = self.estimator(for_travel=True)
        self.poll_flow(est)
        self.drive(est, enc_in=1.0, flow_counts=50, squal=5)  # lifted / featureless floor
        out = est.consume_motion_delta(consumer="t")
        self.assertAlmostEqual(out["travel_inches"], 1.0)
        self.assertFalse(out["flow_ok"])
        self.assertEqual(out["travel_source"], "enc")

    def test_a_bad_poll_falls_back_for_that_poll_only(self):
        """Low quality is judged per poll: the next good poll carries travel on flow again."""
        est = self.estimator(for_travel=True)
        self.poll_flow(est)
        good = 0.8 * 2.54 / CM_PER_COUNT
        self.drive(est, enc_in=1.0, flow_counts=good)
        self.drive(est, enc_in=1.0, flow_counts=50, squal=5)  # a momentary featureless patch
        self.drive(est, enc_in=1.0, flow_counts=good)
        out = est.consume_motion_delta(consumer="t")
        self.assertAlmostEqual(out["travel_inches"], 0.8 + 1.0 + 0.8)
        self.assertTrue(est.flow_state()["ok"])
        self.assertEqual(out["travel_source"], "flow")

    def test_stale_or_lost_flow_falls_back_to_encoders(self):
        est = self.estimator(for_travel=True)
        self.poll_flow(est)
        self.drive(est, enc_in=1.0, flow_counts=10, ts=99.5)  # 0.5 s old: the sensor stopped publishing
        self.assertAlmostEqual(est.consume_motion_delta(consumer="t")["travel_inches"], 1.0)
        self.hub.lost = 3
        self.drive(est, enc_in=1.0, flow_counts=10)
        self.assertAlmostEqual(est.consume_motion_delta(consumer="t")["travel_inches"], 1.0)

    def test_stream_gone_after_publishing_is_not_ok(self):
        est = self.estimator(for_travel=True)
        self.poll_flow(est)
        self.drive(est, enc_in=0.0, flow_counts=0)
        self.assertTrue(est.flow_state()["ok"])
        self.hub.ring.clear()  # region gone (daemon restarted with the sensor off)
        self.poll_flow(est)
        self.assertFalse(est.flow_state()["ok"])
        est._ingest_encoder(enc(1.0, 1.0))
        self.assertAlmostEqual(est.consume_motion_delta(consumer="t")["travel_inches"], 1.0)


if __name__ == "__main__":
    unittest.main()
