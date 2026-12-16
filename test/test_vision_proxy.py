# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Dependency-free tests for vision/vision_proxy.py.

No hardware, no picamera2/dt_apriltags/face_recognition/tflite: vision/vision_proc.py defers all of
those imports into vision_main()'s body specifically so its CMD_*/MODE_* constants -- and therefore
VisionProxy, which only needs those plus procs/shm_slot.ShmSlot (also dependency-free) -- can be
imported and tested on a dev box with none of that installed. See both modules' docstrings.

These tests play the child's role directly: publish a fake payload onto the SAME shared-memory slot
the proxy reads, exactly like drivers/sensor_hub_proxy.py's tests (if any existed) would stand in
for the I2C child. No behavior in the repo consumes VisionProxy yet (shadow-mode pass, see the
vision-process-split plan) -- this file exists to pin the age/staleness/command contract before
anything does.
"""

from __future__ import annotations

import queue
import unittest
from time import monotonic

from procs.shm_slot import ShmSlot
from vision.vision_proc import CMD_RESET_STATS, CMD_SET_MODE, CMD_SET_SENSOR_SLOT
from vision.vision_proxy import CameraRingWatch, VisionProxy, vision_health_check


class VisionProxyTestBase(unittest.TestCase):
    def setUp(self):
        # These are the OWNING slots -- the role build_vision_process() gives the parent in
        # production. Tests publish through them directly to simulate the child, then read back
        # through a VisionProxy attached by name, exactly like the real parent does.
        self.owner_meta = ShmSlot(create=True)
        self.owner_frame = ShmSlot(create=True)
        self.cmd_queue = queue.Queue()
        self.proxy = VisionProxy(self.cmd_queue, self.owner_meta.name, self.owner_frame.name)

    def tearDown(self):
        self.proxy.stop()
        self.owner_meta.close()
        self.owner_frame.close()

    def _publish_meta(self, **overrides):
        payload = {
            "child_ts": monotonic(),
            "ack_id": 0,
            "mode": "all",
            "tags": [],
            "faces": {"boxes": [], "names": []},
            "detections": [],
            "line_result": None,
            "stats": {},
        }
        payload.update(overrides)
        self.owner_meta.publish(payload)
        return payload


class TestNoDataYet(VisionProxyTestBase):
    """Before the child has ever published, every accessor must fail closed -- empty/None, not an
    exception -- exactly like SensorHubProxy behaves before the I2C child's first publish."""

    def test_empty_before_first_publish(self):
        self.assertEqual(self.proxy.latest_tags(), [])
        self.assertEqual(self.proxy.latest_faces(), ([], []))
        self.assertEqual(self.proxy.latest_detections(), [])
        self.assertIsNone(self.proxy.latest_line_result())
        self.assertIsNone(self.proxy.latest_mode())
        self.assertEqual(self.proxy.latest_accel(), {})
        self.assertIsNone(self.proxy.latest_tags_age_sec())
        self.assertIsNone(self.proxy.latest_frame_jpeg())
        self.assertFalse(self.proxy.is_publishing())

    def test_wait_for_data_times_out_when_nothing_published(self):
        self.assertFalse(self.proxy.wait_for_data(timeout_sec=0.2))


class TestMetadataAccessors(VisionProxyTestBase):
    def test_latest_tags(self):
        tags = [{"tag_id": 5, "center": [320.0, 240.0], "corners": [[0, 0]], "tag_family": "tag36h11"}]
        self._publish_meta(tags=tags)
        self.assertEqual(self.proxy.latest_tags(), tags)

    def test_latest_faces(self):
        self._publish_meta(faces={"boxes": [(1, 2, 3, 4)], "names": ["person_a"]})
        boxes, names = self.proxy.latest_faces()
        self.assertEqual(boxes, [(1, 2, 3, 4)])
        self.assertEqual(names, ["person_a"])

    def test_latest_detections(self):
        detections = [{"label": "person", "score": 0.9, "box": [0, 0, 10, 10]}]
        self._publish_meta(detections=detections)
        self.assertEqual(self.proxy.latest_detections(), detections)

    def test_latest_line_result(self):
        self._publish_meta(line_result=[12.5, -3.0])
        self.assertEqual(self.proxy.latest_line_result(), [12.5, -3.0])

    def test_latest_mode(self):
        self._publish_meta(mode="apriltag")
        self.assertEqual(self.proxy.latest_mode(), "apriltag")

    def test_latest_accel(self):
        self._publish_meta(accel={"person": "coral", "face": "hog"})
        self.assertEqual(self.proxy.latest_accel(), {"person": "coral", "face": "hog"})


class TestAgeIsRecomputedLocally(VisionProxyTestBase):
    """The single non-negotiable rule this proxy shares with SensorHubProxy: age comes from the
    payload's OWN timestamp, recomputed at read time, never trusted from the child."""

    def test_age_reflects_elapsed_time_since_child_ts(self):
        stale_ts = monotonic() - 5.0
        self._publish_meta(child_ts=stale_ts, tags=[{"tag_id": 1}])
        age = self.proxy.latest_tags_age_sec()
        self.assertIsNotNone(age)
        self.assertGreaterEqual(age, 4.9)

    def test_fresh_publish_has_near_zero_age(self):
        self._publish_meta()
        age = self.proxy.latest_line_result_age_sec()
        self.assertIsNotNone(age)
        self.assertLess(age, 1.0)

    def test_age_never_negative_even_with_clock_skew(self):
        # A future timestamp (clock skew / racy read) must clamp to 0, not go negative -- mirrors
        # SensorHubProxy._age_of's max(0.0, ...).
        self._publish_meta(child_ts=monotonic() + 10.0)
        age = self.proxy.latest_tags_age_sec()
        self.assertEqual(age, 0.0)


class TestHealthCheck(VisionProxyTestBase):
    def test_is_publishing_true_when_fresh(self):
        self._publish_meta()
        self.assertTrue(self.proxy.is_publishing(max_age_sec=5.0))

    def test_is_publishing_false_when_stale(self):
        self._publish_meta(child_ts=monotonic() - 100.0)
        self.assertFalse(self.proxy.is_publishing(max_age_sec=5.0))


class _FakeRing:
    def __init__(self):
        self.count = 0

    def published(self):
        return self.count

    def heartbeat_age_sec(self):
        return 0.0


class _Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class TestCameraRingWatch(unittest.TestCase):
    def setUp(self):
        self.ring = _FakeRing()
        self.clock = _Clock()
        self.watch = CameraRingWatch(max_age_sec=5.0, open_ring=lambda: self.ring, clock=self.clock)

    def test_advancing_while_frames_arrive(self):
        for _ in range(5):
            self.ring.count += 3
            self.clock.t += 2.0
            self.assertTrue(self.watch.advancing())

    def test_not_advancing_once_the_ring_stops(self):
        self.ring.count = 10
        self.assertTrue(self.watch.advancing())
        self.clock.t += 6.0
        self.assertFalse(self.watch.advancing())
        self.ring.count += 1
        self.assertTrue(self.watch.advancing())

    def test_a_ring_that_cannot_be_opened_is_not_advancing(self):
        def broken():
            raise OSError("no ring")

        watch = CameraRingWatch(max_age_sec=5.0, open_ring=broken, clock=self.clock)
        self.clock.t += 6.0
        self.assertFalse(watch.advancing())


class _Proxy:
    def __init__(self, publishing):
        self.publishing = publishing

    def is_publishing(self):
        return self.publishing


class _Watch:
    def __init__(self, advancing):
        self._advancing = advancing

    def advancing(self):
        return self._advancing


class TestVisionHealthCheck(unittest.TestCase):
    def test_publishing_child_is_healthy(self):
        self.assertTrue(vision_health_check(_Proxy(True), _Watch(True)))

    def test_silent_child_with_frames_arriving_is_unhealthy(self):
        self.assertFalse(vision_health_check(_Proxy(False), _Watch(True)))

    def test_silent_child_with_a_silent_camera_is_left_alone(self):
        self.assertTrue(vision_health_check(_Proxy(False), _Watch(False)))


class TestSetMode(VisionProxyTestBase):
    def test_set_mode_sends_the_command_shape_the_child_expects(self):
        self.proxy.set_mode("security")
        name, args, kwargs, req_id = self.cmd_queue.get_nowait()
        self.assertEqual(name, CMD_SET_MODE)
        self.assertEqual(args, ("security",))
        self.assertEqual(kwargs, {})
        self.assertIsInstance(req_id, int)


class TestRateStats(VisionProxyTestBase):
    def test_vision_rate_stats_reads_named_tracker(self):
        stats = {"capture": {"reads": 3, "mean_dur_ms": 12.0, "max_dur_ms": 20.0}}
        self._publish_meta(stats=stats)
        self.assertEqual(self.proxy.vision_rate_stats("capture"), stats["capture"])
        self.assertIsNone(self.proxy.vision_rate_stats("nonexistent"))

    def test_all_rate_stats_returns_the_whole_block(self):
        stats = {"capture": {"reads": 1}, "frame": {"hz": 9.5}}
        self._publish_meta(stats=stats)
        self.assertEqual(self.proxy.all_rate_stats(), stats)

    def test_complete_reporting_windows_each_reset_the_child(self):
        for worst_gap in (4000.0, 120.0, 110.0):
            stats = {"frame": {"max_dt_ms": worst_gap}}
            self._publish_meta(stats=stats)
            self.assertEqual(self.proxy.all_rate_stats(reset=True), stats)
            self.assertEqual(self.cmd_queue.get_nowait()[0], CMD_RESET_STATS)
            self.assertTrue(self.cmd_queue.empty())

    def test_complete_window_deduplicates_a_prior_named_reset(self):
        self._publish_meta(stats={"capture": {"reads": 1}})
        self.proxy.vision_rate_stats("capture", reset=True)
        self.proxy.all_rate_stats(reset=True)
        self.assertEqual(self.cmd_queue.qsize(), 1)
        self.proxy.all_rate_stats(reset=True)
        self.assertEqual(self.cmd_queue.qsize(), 2)

    def test_reset_sends_cmd_reset_stats_only_once_until_window_closes(self):
        self._publish_meta(stats={"capture": {"reads": 1}})
        self.proxy.vision_rate_stats("capture", reset=True)
        self.proxy.vision_rate_stats("capture", reset=True)
        self.assertEqual(self.cmd_queue.qsize(), 1)
        name, _, _, _ = self.cmd_queue.get_nowait()
        self.assertEqual(name, CMD_RESET_STATS)
        # Only a fresh window (proxy._window_done()) re-arms the reset request, same dedup rule as
        # SensorHubProxy._stat()/_window_done -- the last consumer of a shared reporting window
        # closes it for everyone.
        self.proxy._window_done()
        self.proxy.vision_rate_stats("capture", reset=True)
        self.assertEqual(self.cmd_queue.qsize(), 1)


class TestReadDuringAWrite(VisionProxyTestBase):
    """A read that lands while the child is mid-write is served the last stable snapshot (2026-10-28: one such
    read made follow-me quit "camera unavailable")."""

    def _mid_write(self, slot):
        slot.read = lambda retries=8: None
        slot.last_fail_reason = "mid_write"

    def test_mid_write_read_keeps_the_last_snapshot(self):
        self._publish_meta(detections=[{"label": "person", "score": 0.7, "box": [0, 0, 1, 1]}])
        self.assertTrue(self.proxy.is_publishing())
        self._mid_write(self.proxy._meta_slot)
        self.assertTrue(self.proxy.is_publishing())
        self.assertEqual(len(self.proxy.latest_detections()), 1)

    def test_a_stopped_child_still_reads_stale(self):
        self._publish_meta(child_ts=monotonic() - 10.0)
        self.proxy.latest_detections()
        self._mid_write(self.proxy._meta_slot)
        self.assertFalse(self.proxy.is_publishing(max_age_sec=5.0))

    def test_nothing_published_is_still_nothing(self):
        self.assertFalse(self.proxy.is_publishing())
        self.assertEqual(self.proxy.latest_detections(), [])

    def test_frame_slot_too(self):
        self.owner_frame.publish({"child_ts": monotonic(), "jpeg": b"\xff\xd8a"})
        self.assertEqual(self.proxy.latest_frame_jpeg(), b"\xff\xd8a")
        self._mid_write(self.proxy._frame_slot)
        self.assertEqual(self.proxy.latest_frame_jpeg(), b"\xff\xd8a")


class TestSensorSlot(VisionProxyTestBase):
    def test_restarted_child_is_told_the_sensor_slot_again(self):
        self.proxy.set_sensor_slot("psm_tof")
        self.proxy.set_sensor_slot("psm_tof")  # deduplicated
        self.assertEqual(self.cmd_queue.get_nowait()[:2], (CMD_SET_SENSOR_SLOT, ("psm_tof",)))
        self.assertTrue(self.cmd_queue.empty())
        new_queue = queue.Queue()
        self.proxy.rebind(new_queue)
        self.assertEqual(new_queue.get_nowait()[:2], (CMD_SET_SENSOR_SLOT, ("psm_tof",)))
        self.assertTrue(self.cmd_queue.empty())

    def test_rebind_sends_nothing_when_no_slot_was_set(self):
        new_queue = queue.Queue()
        self.proxy.rebind(new_queue)
        self.assertTrue(new_queue.empty())


class TestFrameSlot(VisionProxyTestBase):
    def test_latest_frame_jpeg_and_age(self):
        ts = monotonic()
        self.owner_frame.publish({"child_ts": ts, "jpeg": b"\xff\xd8fake-jpeg-bytes"})
        self.assertEqual(self.proxy.latest_frame_jpeg(), b"\xff\xd8fake-jpeg-bytes")
        age = self.proxy.latest_frame_age_sec()
        self.assertIsNotNone(age)
        self.assertLess(age, 1.0)

    def test_no_frame_published_yet(self):
        self.assertIsNone(self.proxy.latest_frame_jpeg())


if __name__ == "__main__":
    unittest.main()
