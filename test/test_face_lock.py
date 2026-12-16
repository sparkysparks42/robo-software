# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest

import numpy as np

from behaviors.face_lock import FaceLock

BIG = (100, 300, 300, 100)
SMALL = (100, 450, 150, 400)


def _e(*xyz):
    v = np.zeros(512, np.float32)
    v[: len(xyz)] = xyz
    return v / np.linalg.norm(v)


OWNER = _e(1, 0, 0)
STRANGER = _e(0, 1, 0)


class FaceLockTests(unittest.TestCase):
    def setUp(self):
        self.lock = FaceLock(match_dist=0.6, track_dist=0.85, track_sec=2.0, lost_sec=12.0, template_alpha=0.2)

    def test_locks_the_largest_face_first(self):
        box, event = self.lock.update([SMALL, BIG], [STRANGER, OWNER], 0.0)
        self.assertEqual((box, event), (BIG, "locked"))
        box, event = self.lock.update([SMALL, BIG], [OWNER, STRANGER], 1.0)
        self.assertEqual((box, event), (SMALL, "matched"), "follows the embedding, not the size")

    def test_a_stranger_alone_is_not_followed_once_the_lock_is_old(self):
        self.lock.update([BIG], [OWNER], 0.0)
        self.assertEqual(self.lock.update([BIG], [STRANGER], 5.0), (None, "searching"))

    def test_only_face_in_view_tracks_on_a_looser_distance_while_recent(self):
        self.lock.update([BIG], [OWNER], 0.0)
        loose = _e(1, 3, 0)  # ~0.68 from the owner: too far to match, close enough to track
        self.assertEqual(self.lock.update([SMALL], [loose], 1.0), (SMALL, "tracked"))
        self.assertEqual(self.lock.update([SMALL], [loose], 2.5), (SMALL, "tracked"), "tracking renews the window")
        self.assertEqual(self.lock.update([SMALL, BIG], [loose, STRANGER], 3.0), (None, "searching"),
                         "never on continuity with two faces in view")

    def test_edge_face_without_embedding_tracks_only_when_recent(self):
        self.lock.update([BIG], [OWNER], 0.0)
        self.assertEqual(self.lock.update([SMALL], [None], 1.0), (SMALL, "tracked"))
        self.assertEqual(self.lock.update([SMALL], [None], 4.0), (None, "searching"))

    def test_waits_for_a_whole_face_before_locking(self):
        self.assertEqual(self.lock.update([BIG], [None], 0.0), (None, "searching"))
        self.assertFalse(self.lock.locked)

    def test_released_after_lost_sec_then_the_next_face_locks(self):
        self.lock.update([BIG], [OWNER], 0.0)
        self.assertEqual(self.lock.update([BIG], [STRANGER], 11.0), (None, "searching"))
        self.assertEqual(self.lock.update([BIG], [STRANGER], 12.5), (None, "released"))
        self.assertEqual(self.lock.update([BIG], [STRANGER], 13.0), (BIG, "locked"))

    def test_template_follows_a_turning_head_and_keeps_the_seed(self):
        self.lock.update([BIG], [OWNER], 0.0)
        t = 0.0
        for k in range(1, 8):  # the head turns gradually; each step is a firm match
            t += 1.0
            box, event = self.lock.update([BIG, SMALL], [_e(1, 0.25 * k, 0), STRANGER], t)
            self.assertEqual((box, event), (BIG, "matched"))
        self.assertEqual(self.lock.update([SMALL], [OWNER], t + 1.0)[1], "matched", "the seed still matches")

    def test_without_embedder_follows_the_largest_face(self):
        self.assertEqual(self.lock.update([SMALL, BIG], [None, None], 0.0, embedder=False), (BIG, "locked"))
        self.assertEqual(self.lock.update([SMALL], [None], 1.0, embedder=False), (SMALL, "matched"))

    def test_reset_unlocks(self):
        self.lock.update([BIG], [OWNER], 0.0)
        self.lock.reset()
        self.assertEqual(self.lock.update([SMALL], [STRANGER], 1.0), (SMALL, "locked"))


if __name__ == "__main__":
    unittest.main()
