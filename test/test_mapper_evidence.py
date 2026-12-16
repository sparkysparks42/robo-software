# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest

import numpy as np

from mapping.mapper_evidence import new_evidence_for_grid, pad_evidence_with_grid


class TestNewEvidenceForGrid(unittest.TestCase):
    def test_evidence_starts_aligned_with_grid(self):
        grid = np.zeros((6, 8), dtype=np.float32)
        evidence = new_evidence_for_grid(grid)

        self.assertEqual(evidence.count.shape, grid.shape)
        self.assertEqual(evidence.last_seen_s.shape, grid.shape)
        self.assertEqual(np.count_nonzero(evidence.count), 0)
        self.assertEqual(np.count_nonzero(evidence.last_seen_s), 0)

    def test_rejects_non_2d_input(self):
        with self.assertRaisesRegex(ValueError, "occupancy grid must be 2-D"):
            new_evidence_for_grid(np.zeros((2, 3, 4), dtype=np.float32))


class TestPadEvidenceWithGrid(unittest.TestCase):
    def test_padding_matches_grid_growth(self):
        grid = np.zeros((2, 3), dtype=np.float32)
        evidence = new_evidence_for_grid(grid)
        evidence.count[0, 0] = 7
        evidence.last_seen_s[0, 0] = 123.0

        grown = np.pad(grid, ((1, 2), (3, 4)), mode="constant", constant_values=0.0)
        pad_evidence_with_grid(
            evidence, pad_top=1, pad_bottom=2, pad_left=3, pad_right=4, expected_shape=grown.shape,
        )

        self.assertEqual(evidence.count.shape, grown.shape)
        self.assertEqual(evidence.count[1, 3], 7)
        self.assertEqual(evidence.last_seen_s[1, 3], 123.0)

    def test_rejects_shape_mismatch(self):
        grid = np.zeros((2, 3), dtype=np.float32)
        evidence = new_evidence_for_grid(grid)

        with self.assertRaisesRegex(ValueError, "evidence shape mismatch"):
            pad_evidence_with_grid(
                evidence, pad_top=1, pad_bottom=0, pad_left=0, pad_right=0, expected_shape=(9, 9),
            )


if __name__ == "__main__":
    unittest.main()
