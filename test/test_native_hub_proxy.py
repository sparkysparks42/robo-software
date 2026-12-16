# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""drivers/native_hub_proxy.NativeSensorHubProxy against a fake robosense_py: ages computed locally,
heading deltas with clamp/remainder and epoch resets, tip events, ToF samples, stats windows, servo
writes."""

import unittest
from unittest import mock

from drivers import native_hub_proxy
from drivers.native_hub_proxy import NativeSensorHubProxy


class FakeRs:
    def __init__(self):
        self.streams = {"imu": None, "encoder": None, "battery": None, "proximity": None, "distance_array": None}
        self.rings = {"tip": [], "proximity": [], "optical_flow": []}

    @property
    def tips(self):
        return self.rings["tip"]

    @tips.setter
    def tips(self, value):
        self.rings["tip"] = value

    def latest(self, stream, prefix="robosense"):
        return self.streams.get(stream)

    def since(self, stream, cursor, prefix="robosense"):
        ring = self.rings[stream]
        newest = len(ring)
        if cursor >= newest:
            return [], newest, 0
        return ring[cursor:], newest, 0

    def reader(self, stream, prefix="robosense"):
        return None


class FakeClient:
    def __init__(self):
        self.calls = []
        self.stats_reply = {
            "ok": True,
            "tasks": [
                {"name": "battery", "configured_hz": 0.5, "achieved_hz": 0.5, "window_sec": 10.0,
                 "interval_mean_us": 2e6, "interval_p95_us": 2e6, "interval_max_us": 2.0002e6, "gaps_ge_2x": 0,
                 "dur_mean_us": 350.0, "dur_max_us": 360.0},
                {"name": "encoder", "configured_hz": 50.0, "achieved_hz": 50.0, "window_sec": 10.0,
                 "interval_mean_us": 20000.0, "interval_p95_us": 20500.0, "interval_max_us": 21000.0,
                 "gaps_ge_2x": 1, "dur_mean_us": 680.0, "dur_max_us": 700.0},
                {"name": "imu", "configured_hz": 0.0, "achieved_hz": 0.0, "window_sec": 10.0},
                {"name": "proximity", "configured_hz": 20.0, "achieved_hz": 20.0, "window_sec": 10.0,
                 "interval_mean_us": 50000.0, "interval_p95_us": 50500.0, "interval_max_us": 51000.0,
                 "gaps_ge_2x": 0, "dur_mean_us": 1640.0, "dur_max_us": 1660.0},
            ],
            "proximity": {
                "left": {"readings": 200, "not_ready": 0, "read_mean_us": 820.0, "read_max_us": 840.0},
                "right": {"readings": 199, "not_ready": 1, "read_mean_us": 818.0, "read_max_us": 835.0},
            },
            "distance_array": {"configured_hz": 5.0, "achieved_hz": 5.1, "frames": 51, "checks": 149,
                               "window_sec": 10.0, "interval_mean_us": 196000.0, "interval_max_us": 200800.0,
                               "gaps_ge_2x": 0, "read_mean_us": 8500.0, "read_max_us": 8960.0,
                               "check_mean_us": 247.0, "check_max_us": 260.0},
            "imu": {"configured_hz": 225.0, "achieved_hz": 225.8, "samples": 2258, "window_sec": 10.0,
                    "interval_mean_us": 4428.0, "interval_p95_us": 4600.0, "interval_max_us": 4740.0,
                    "gaps_ge_2x": 0, "read_mean_us": 820.0, "read_max_us": 840.0},
        }

    def stats(self, reset=False):
        self.calls.append(("stats", reset))
        return self.stats_reply

    def reset_encoder_zero(self):
        self.calls.append(("reset_encoder_zero",))
        return {"ts": 1.0, "left_ticks": 0, "right_ticks": 0}

    def reset_imu_heading(self):
        self.calls.append(("reset_imu_heading",))
        return 1

    def recalibrate_imu(self):
        raise OSError("daemon down")

    def servo_set(self, channel, position):
        self.calls.append(("servo_set", channel, position))
        return {"ok": True}


def imu(total, epoch=0, ts=100.0):
    return {"ts": ts, "heading_deg_total": total, "heading_epoch": epoch}


class TestNativeHubProxy(unittest.TestCase):
    def setUp(self):
        self.rs = FakeRs()
        self.client = FakeClient()
        self.hub = NativeSensorHubProxy(rs=self.rs, client=self.client)

    def test_ages_are_computed_from_sample_ts(self):
        self.rs.streams["encoder"] = {"ts": 90.0, "left_inches": 1.0}
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.0):
            self.assertAlmostEqual(self.hub.latest_encoder_age_sec(), 10.0)
            self.assertIsNone(self.hub.latest_imu_age_sec())
            snap = self.hub.latest_snapshot()
        self.assertAlmostEqual(snap["encoder_age_sec"], 10.0)
        self.assertIsNone(snap["proximity"])

    def test_snapshot_seq_grows_with_new_encoder_and_floor_samples(self):
        # mapping/runtime.py and mapping/motion_estimator.py ingest a snapshot only when seq grows.
        self.rs.streams["encoder"] = {"ts": 90.0, "left_inches": 1.0}
        first = self.hub.latest_snapshot()["seq"]
        self.rs.streams["imu"] = imu(5.0, ts=95.0)
        self.assertEqual(self.hub.latest_snapshot()["seq"], first)  # SensorHub's seq ignores the IMU too
        self.rs.streams["proximity"] = {"ts": 90.05, "distance_cm": 20.0, "valid": True, "sensor": "left"}
        second = self.hub.latest_snapshot()["seq"]
        self.assertGreater(second, first)
        self.rs.streams["encoder"] = {"ts": 90.07, "left_inches": 1.2}
        self.assertGreater(self.hub.latest_snapshot()["seq"], second)

    def test_heading_delta_starts_at_current_total_and_clamps(self):
        self.rs.streams["imu"] = imu(500.0)
        self.assertEqual(self.hub.pop_heading_delta_deg(), 0.0)  # history before the proxy is not replayed
        self.rs.streams["imu"] = imu(512.0)
        self.assertEqual(self.hub.pop_heading_delta_deg(max_abs_deg=8.0), 8.0)
        self.assertEqual(self.hub.pop_heading_delta_deg(max_abs_deg=8.0), 4.0)  # remainder
        self.assertEqual(self.hub.pop_heading_delta_deg(), 0.0)

    def test_heading_epoch_change_restarts_cursor_at_zero(self):
        self.rs.streams["imu"] = imu(100.0)
        self.hub.pop_heading_delta_deg()
        self.rs.streams["imu"] = imu(3.0, epoch=1)  # daemon zeroed, then turned 3 deg
        self.assertEqual(self.hub.pop_heading_delta_deg(), 3.0)

    def test_tip_events_are_drained_once(self):
        self.rs.tips = [{"from": "unknown", "to": "upright"}]
        hub = NativeSensorHubProxy(rs=self.rs, client=self.client)  # starts after the first event
        self.rs.tips.append({"from": "upright", "to": "on_back"})
        self.assertEqual(hub.pop_tip_events(), [{"from": "upright", "to": "on_back"}])
        self.assertEqual(hub.pop_tip_events(), [])

    def test_commands(self):
        self.assertEqual(self.hub.reset_encoder_zero()["left_ticks"], 0)
        self.assertTrue(self.hub.reset_imu_heading())
        self.assertFalse(self.hub.recalibrate_imu())  # an error is reported, not raised
        self.hub.servo_hat.move_servo_position(1, 54.7)
        self.assertIn(("servo_set", 1, 54.7), self.client.calls)

    def test_tof_reads_fail_closed_without_the_daemon(self):
        self.assertIsNone(self.hub.latest_proximity())
        self.assertIsNone(self.hub.latest_proximity_age_sec())
        self.assertIsNone(self.hub.refresh_proximity_now())
        self.assertIsNone(self.hub.latest_distance_array())
        self.assertEqual(self.hub.latest_proximities(), {})
        self.assertEqual(self.hub.proximity_diagnose_missing(), "native:no_proximity_stream")

    def test_proximity_sample(self):
        left = {"ts": 99.9, "distance_cm": 12.1, "status": 0, "valid": True, "sensor": "left"}
        right = {"ts": 99.95, "distance_cm": 7.7, "status": 0, "valid": True, "sensor": "right"}
        self.rs.streams["proximity"] = {**right, "sensors": {"left": left, "right": right}, "poll_ts": 99.95}
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.0):
            self.assertAlmostEqual(self.hub.latest_proximity_age_sec(), 0.05)
            snap = self.hub.latest_snapshot()
        self.assertEqual(self.hub.latest_proximity()["sensor"], "right")
        self.assertEqual(self.hub.latest_proximities()["left"]["distance_cm"], 12.1)
        self.assertEqual(self.hub.refresh_proximity_now()["distance_cm"], 7.7)
        self.assertAlmostEqual(snap["proximity_age_sec"], 0.05)
        hub = NativeSensorHubProxy(rs=self.rs, client=self.client, proximity_enable=False)
        self.assertIsNone(hub.latest_proximity())

    def test_distance_array_sample(self):
        self.rs.streams["distance_array"] = {"ts": 99.8, "valid": True, "valid_zones": 56, "resolution": 64,
                                             "min_distance_mm": 191, "distance_mm": [191] * 64}
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.0):
            self.assertAlmostEqual(self.hub.latest_distance_array_age_sec(), 0.2)
        self.assertEqual(self.hub.refresh_distance_array_now()["min_distance_mm"], 191)
        hub = NativeSensorHubProxy(rs=self.rs, client=self.client, distance_array_enable=False)
        self.assertIsNone(hub.latest_distance_array())

    def test_proximity_rate_stats_from_the_stream_not_the_daemon_window(self):
        self.rs.rings["proximity"] = [{"poll_ts": 10.0 + 0.05 * i} for i in range(5)]
        stats = self.hub.proximity_rate_stats(reset=True)
        self.assertEqual(stats["samples"], 4)
        self.assertAlmostEqual(stats["hz"], 20.0)
        self.assertAlmostEqual(stats["max_dt"], 0.05)
        self.rs.rings["proximity"].append({"poll_ts": 10.4})  # one 200 ms gap
        stats = self.hub.proximity_rate_stats(reset=True)
        self.assertEqual(stats["samples"], 1)
        self.assertAlmostEqual(stats["max_dt"], 0.2)
        self.assertEqual(self.client.calls, [])  # the daemon's stats window is left alone

    def test_one_stats_reset_per_telemetry_window(self):
        imu_stats = self.hub.imu_rate_stats(reset=True)
        i2c = self.hub.i2c_rate_stats(reset=True)
        self.assertEqual(self.client.calls, [("stats", True)])
        self.assertAlmostEqual(imu_stats["achieved_hz"], 225.8)
        self.assertAlmostEqual(i2c["imu"]["mean_dt_ms"], 4.428)
        self.assertEqual(i2c["enc"]["late"], 1)
        self.assertAlmostEqual(i2c["enc"]["mean_dur_ms"], 0.68)
        self.assertAlmostEqual(i2c["batt"]["hz"], 0.5)
        self.assertAlmostEqual(i2c["prox"]["hz"], 20.0)
        self.assertAlmostEqual(i2c["proxL"]["mean_dur_ms"], 0.82)
        self.assertEqual(i2c["proxR"]["reads"], 200)
        self.assertAlmostEqual(i2c["tof"]["hz"], 5.1)
        self.assertAlmostEqual(i2c["tof"]["max_dur_ms"], 8.96)
        self.assertEqual(i2c["tofchk"]["reads"], 149)
        self.hub.i2c_rate_stats(reset=True)  # next window
        self.assertEqual(self.client.calls, [("stats", True), ("stats", True)])

    def _all_up(self, now=100.0):
        self.rs.streams.update(
            imu=imu(0.0, ts=now), encoder={"ts": now},
            proximity={"ts": now, "sensors": {"left": {"ts": now, "status": 0}, "right": {"ts": now, "status": 4}}},
            distance_array={"ts": now, "valid": True},
        )
        self.client.stats_reply["servo_up"] = True

    def test_sensor_status_all_working(self):
        self._all_up()
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.5):
            status = self.hub.sensor_status(1.5)
        # The right floor sensor's out-of-range reading (status 4) still counts as working.
        self.assertEqual(status, {"L": True, "R": True, "ENC": True, "IMU": True, "8x8": True, "SRV": True})
        self.assertEqual(self.client.calls, [("stats", False)])  # the stats window is not reset

    def test_sensor_status_failures(self):
        self._all_up()
        self.rs.streams["proximity"]["sensors"]["left"]["status"] = -1  # failed read
        del self.rs.streams["proximity"]["sensors"]["right"]  # never came up
        self.rs.streams["encoder"] = {"ts": 90.0}  # stale
        self.rs.streams["distance_array"] = {"ts": 100.0, "valid": False}
        self.client.stats_reply["servo_up"] = False
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.5):
            status = self.hub.sensor_status(1.5)
        self.assertEqual(status, {"L": False, "R": False, "ENC": False, "IMU": True, "8x8": False, "SRV": False})

    def test_sensor_status_lists_flow_only_when_enabled(self):
        self._all_up()
        self.client.stats_reply["optical_flow"] = None  # not in this robot's config
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.5):
            self.assertNotIn("FLOW", self.hub.sensor_status(1.5))
        self.assertIsNone(self.hub.optical_flow_state())

    def test_sensor_status_flow_up_and_fresh(self):
        self._all_up()
        self.client.stats_reply["optical_flow"] = {"enabled": True, "up": True, "squal": 104}
        self.rs.streams["optical_flow"] = {"ts": 100.4, "squal": 104}
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.5):
            self.assertTrue(self.hub.sensor_status(1.5)["FLOW"])
            self.assertEqual(self.hub.optical_flow_state()["squal"], 104)

    def test_sensor_status_flow_down_or_stale(self):
        self._all_up()
        self.client.stats_reply["optical_flow"] = {"enabled": True, "up": False, "down_reason": "stopped answering"}
        self.rs.streams["optical_flow"] = {"ts": 100.4}
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.5):
            self.assertFalse(self.hub.sensor_status(1.5)["FLOW"])
        hub = NativeSensorHubProxy(client=self.client, rs=self.rs)
        self.client.stats_reply["optical_flow"] = {"enabled": True, "up": True}
        self.rs.streams["optical_flow"] = {"ts": 90.0}  # up per the daemon, but nothing new published
        with mock.patch.object(native_hub_proxy, "monotonic", return_value=100.5):
            self.assertFalse(hub.sensor_status(1.5)["FLOW"])

    def test_sensor_status_reads_servo_at_most_every_2s(self):
        self._all_up()
        for now in (100.0, 101.0, 102.5):
            with mock.patch.object(native_hub_proxy, "monotonic", return_value=now):
                self.hub.sensor_status(1.5)
        self.assertEqual(self.client.calls, [("stats", False), ("stats", False)])


if __name__ == "__main__":
    unittest.main()
