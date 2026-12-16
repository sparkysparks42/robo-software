# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Household objects (config.py OBJECT_*): the class catalog, temporary-object marks in the mapper, the watcher
sending every checked frame's objects, and the map drawing them."""

import tempfile
import unittest
from time import monotonic
from unittest.mock import Mock, patch

import numpy as np

import config
from mapping import map2d, person_map, person_marks
from mapping.map2d import Pose, SimpleMapper
from mapping.person_marks import PersonMarks
from mapping.render_map import render_grid_to_image
from vision import persondetect


class CatalogTest(unittest.TestCase):
    GROUPS = (config.OBJECT_ANCHOR_LABELS, config.OBJECT_TEMPORARY_LABELS, config.OBJECT_SEEN_LABELS)

    def test_every_class_is_a_coco_label(self):
        coco = {v.lower() for v in persondetect._labels.values()}
        for label in sum(self.GROUPS, ()):
            self.assertIn(label, coco)

    def test_each_class_in_one_group_and_none_is_a_person_map_label(self):
        labels = sum(self.GROUPS, ())
        self.assertEqual(len(labels), len(set(labels)))
        self.assertFalse(set(labels) & set(config.PERSON_MAP_LABELS))

    def test_on_by_default(self):
        if not config.OBJECT_MAP_ENABLE:
            self.skipTest("OBJECT_MAP_ENABLE turned off in this environment")
        self.assertEqual(config.OBJECT_MARK_LABELS, config.OBJECT_TEMPORARY_LABELS)
        self.assertTrue(set(config.OBJECT_ANCHOR_LABELS) <= set(config.LANDMARK_LABELS))


class ObjectMarksTest(unittest.TestCase):
    def setUp(self):
        d = tempfile.mkdtemp()
        p = patch.object(map2d, "PERSON_MAP_FILE", d + "/people.json")
        p.start()
        self.addCleanup(p.stop)

    def test_kept_apart_from_people_and_cleared_with_them(self):
        m = SimpleMapper()
        m.observe_objects({"mono_ts": 1.0, "view": None,
                           "sightings": [{"label": "chair", "x_cm": 120.0, "y_cm": 0.0, "score": 0.7}]})
        self.assertEqual([x["label"] for x in m.object_marks.to_list()], ["chair"])
        self.assertEqual(m.person_marks.to_list(), [])
        m.clear_people()
        self.assertEqual(m.object_marks.to_list(), [])

    def test_journal_names_the_kind(self):
        marks = PersonMarks(kind="object")
        with patch.object(person_marks.logger, "info") as info:
            marks.update({"sightings": [{"label": "chair", "x_cm": 1.0, "y_cm": 2.0}], "view": None})
        fmt, kind = info.call_args[0][:2]
        self.assertEqual((fmt.split()[1], kind), ("%s-mark", "object"))


class WatcherTest(unittest.TestCase):
    def _tick(self, mark_labels):
        mapper = Mock()
        mapper.pose = Pose(0.0, 0.0, 0.0)
        vision = Mock()
        vision.latest_person_check.return_value = {"ts": monotonic(), "detections": [], "objects": []}
        w = person_map.PersonMapWatcher(mapper, vision)
        with patch.object(person_map, "OBJECT_MARK_LABELS", mark_labels), \
                patch.object(w._aim, "steady", return_value=None), \
                patch.object(w._aim, "at", return_value=(0.0, 0.0, 0.0, 93.0, 90.0)):
            w.tick()
        return mapper

    def test_every_frame_goes_out_even_without_objects(self):
        # A frame that does not show the chair is what clears its mark.
        mapper = self._tick(("chair",))
        mapper.observe_objects.assert_called_once()
        self.assertEqual(mapper.observe_objects.call_args[0][0]["sightings"], [])

    def test_nothing_sent_when_off(self):
        self._tick(()).observe_objects.assert_not_called()


class RenderTest(unittest.TestCase):
    def test_objects_are_drawn(self):
        grid = np.zeros((40, 40), np.float32)
        grid[0, 0] = grid[39, 39] = 1.0  # extent for the crop
        args = dict(cell_cm=10.0, origin_col=20, origin_row=20, max_px=400)
        plain = render_grid_to_image(grid, **args)
        drawn = render_grid_to_image(grid, objects=[{"label": "chair", "x_cm": 50.0, "y_cm": 50.0}], **args)
        self.assertEqual(plain.shape, drawn.shape)
        self.assertGreater(int(np.abs(drawn.astype(int) - plain.astype(int)).sum()), 0)


if __name__ == "__main__":
    unittest.main()
