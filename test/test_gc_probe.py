# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import gc
import unittest

from gc_probe import GCProbe, format_gc_stats


class FakeClock:
    def __init__(self): self.t = 0.0
    def __call__(self): return self.t
    def advance(self, dt): self.t += dt


class GCProbeTest(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.probe = GCProbe(clock=self.clock)

    def _collect(self, gen, pause):
        self.probe._callback("start", {"generation": gen})
        self.clock.advance(pause)
        self.probe._callback("stop", {"generation": gen, "collected": 0, "uncollectable": 0})

    def test_records_pause_per_generation(self):
        self._collect(0, 0.001)
        self._collect(2, 0.040)
        s = self.probe.stats()
        self.assertEqual(s["gen0"], 1)
        self.assertEqual(s["gen2"], 1)
        self.assertAlmostEqual(s["pause_max_ms"], 40.0, places=6)
        self.assertAlmostEqual(s["gen2_pause_max_ms"], 40.0, places=6)
        self.assertAlmostEqual(s["pause_total_ms"], 41.0, places=6)

    def test_pause_fraction_separates_a_steady_tax_from_a_rare_stall(self):
        self.clock.advance(1.0)
        self._collect(2, 0.040)
        s = self.probe.stats()
        self.assertLess(s["pause_fraction"], 0.05)
        self.assertGreater(s["pause_max_ms"], 30.0)

    def test_stop_without_start_is_ignored(self):
        self.probe._callback("stop", {"generation": 0})
        self.assertEqual(self.probe.stats()["collections"], 0)

    def test_reset(self):
        self._collect(1, 0.005)
        self.probe.stats(reset=True)
        s = self.probe.stats()
        self.assertEqual(s["collections"], 0)
        self.assertEqual(s["pause_max_ms"], 0.0)

    def test_install_is_idempotent_and_removable(self):
        before = len(gc.callbacks)
        self.assertTrue(self.probe.install())
        self.assertFalse(self.probe.install())
        self.assertEqual(len(gc.callbacks), before + 1)
        self.assertTrue(self.probe.uninstall())
        self.assertEqual(len(gc.callbacks), before)

    def test_format_is_empty_for_no_stats(self):
        self.assertEqual(format_gc_stats(None), "")
        self.assertIn("gc(", format_gc_stats(self.probe.stats()))


if __name__ == "__main__":
    unittest.main()
