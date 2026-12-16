# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The web map renders on the mapping process's own clock (operator finding 2026-09-25).

Renders used to happen only when a behavior happened to call save(), so during explore the web map
froze through every blocking step -- a drive segment, a spin, a viewpoint sweep -- and moved in
jumps. SimpleMapper.render_if_due() now runs on the mapping child's queue-wait timeout and after
every update (mapping/proc.py::mapping_main), and in the in-process worker loop
(mapping/runtime.py) -- rendering whenever something drawn changed, at most every
MAP_RENDER_EVERY_SEC. No hardware; SimpleMapper is pure numpy/opencv.
"""

import tempfile
import unittest
from pathlib import Path
from queue import Empty
from unittest.mock import MagicMock, patch

import mapping.map2d as map2d_mod
from mapping.map2d import SimpleMapper
from mapping.proc import _STOP, mapping_main
from mapping.runtime import MappingWorker


def _small_mapper():
    return SimpleMapper(width_cm=100, height_cm=100, cell_cm=5)


class TestRenderIfDue(unittest.TestCase):
    def test_renders_when_dirty_then_skips_until_something_changes(self):
        mapper = _small_mapper()
        with tempfile.TemporaryDirectory() as tmp:
            png = str(Path(tmp) / "latest_map.png")
            self.assertTrue(mapper.render_if_due(png))  # a fresh mapper starts dirty
            self.assertTrue(Path(png).exists())
            with patch.object(map2d_mod, "MAP_RENDER_EVERY_SEC", 0.0):
                self.assertFalse(mapper.render_if_due(png), "nothing changed -- idle must cost nothing")
                mapper.set_pose(20.0, 0.0, 90.0)  # the robot moving is a render-relevant change
                self.assertTrue(mapper.render_if_due(png))

    def test_respects_the_render_interval(self):
        mapper = _small_mapper()
        with tempfile.TemporaryDirectory() as tmp:
            png = str(Path(tmp) / "latest_map.png")
            mapper.render_if_due(png)
            mapper.mark_point(10.0, 10.0, obstacle=True)
            with patch.object(map2d_mod, "MAP_RENDER_EVERY_SEC", 1000.0):
                self.assertFalse(mapper.render_if_due(png), "too soon after the last render")
            with patch.object(map2d_mod, "MAP_RENDER_EVERY_SEC", 0.0):
                self.assertTrue(mapper.render_if_due(png))

    def test_save_renders_through_the_same_path(self):
        mapper = _small_mapper()
        with tempfile.TemporaryDirectory() as tmp, patch.object(SimpleMapper, "render_if_due") as rid:
            mapper.save(out_png=str(Path(tmp) / "map.png"), out_dir=tmp)
        rid.assert_called_once()

    def test_png_write_is_atomic(self):
        """The web server re-reads the PNG every second while renders now land mid-drive: write to a
        temp file and rename, never leave a half-written or temp file behind."""
        mapper = _small_mapper()
        with tempfile.TemporaryDirectory() as tmp:
            mapper.render(str(Path(tmp) / "latest_map.png"))
            names = sorted(p.name for p in Path(tmp).iterdir())
        self.assertEqual(names, ["latest_map.png", "latest_map_cropped.png"])


class _ScriptedQueue:
    """Stands in for the child's multiprocessing queue: each get() returns (or raises) the next item."""

    def __init__(self, items):
        self._items = list(items)

    def get(self, timeout=None):
        item = self._items.pop(0)
        if isinstance(item, BaseException) or (isinstance(item, type) and issubclass(item, BaseException)):
            raise item
        return item


class TestMappingChildRendersOnItsOwnClock(unittest.TestCase):
    def _run_child(self, items, render_side_effect=None):
        with patch.object(SimpleMapper, "load", return_value=False), \
             patch.object(SimpleMapper, "render_if_due", side_effect=render_side_effect) as rid:
            mapping_main(_ScriptedQueue(items), {"width_cm": 100, "height_cm": 100, "cell_cm": 5})
        return rid

    def test_renders_on_an_idle_queue_timeout_without_any_save(self):
        rid = self._run_child([Empty, _STOP])
        self.assertEqual(rid.call_count, 1)

    def test_renders_after_every_applied_update(self):
        rid = self._run_child([("set_pose", (1.0, 2.0, 3.0), {}), ("set_pose", (4.0, 5.0, 6.0), {}), _STOP])
        self.assertEqual(rid.call_count, 2)

    def test_a_failing_render_never_stops_the_map_applying_updates(self):
        rid = self._run_child(
            [Empty, ("set_pose", (1.0, 2.0, 3.0), {}), _STOP], render_side_effect=RuntimeError("boom"),
        )
        self.assertEqual(rid.call_count, 2)  # kept serving past both failures, then stopped cleanly


class TestInProcessWorkerRendersOnItsOwnClock(unittest.TestCase):
    def _worker(self, mapper):
        return MappingWorker(
            mapper,
            proximity_edge_distance_cm=10.0,
            proximity_stop_distance_cm=10.0,
            proximity_left_forward_cm=0.0,
            proximity_left_lateral_cm=0.0,
            proximity_right_forward_cm=0.0,
            proximity_right_lateral_cm=0.0,
            proximity_sensor_pitch_down_deg=0.0,
        )

    def test_calls_render_if_due_on_an_in_process_mapper(self):
        mapper = _small_mapper()
        worker = self._worker(mapper)
        with patch.object(SimpleMapper, "render_if_due") as rid:
            worker._render_if_due()
        rid.assert_called_once()

    def test_skips_quietly_for_a_remote_mapper(self):
        """Under PROC_MAPPING_PROCESS the child runs the clock itself; the parent-side RemoteMapper
        has no render_if_due and must not grow a per-tick IPC message for it."""
        worker = self._worker(_small_mapper())
        worker._mapper = MagicMock(spec=["save", "render"])
        worker._render_if_due()  # must not raise


if __name__ == "__main__":
    unittest.main()
