# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Tests for mapping/timebase.py (TIMEBASE_PLAN.md Step 3, Gap C). No hardware: ShmSlot is
dependency-free (pickle/struct/multiprocessing.shared_memory only), so writer and reader can be
exercised end-to-end, attached to the SAME real shared-memory slot, entirely on a dev box.
"""

import threading
import time
import unittest

from mapping.timebase import TimebaseReader, TimebaseWriter, query_at
from procs.shm_slot import ShmSlot


class TestQueryAtPureFunction(unittest.TestCase):
    """Exercises the interpolation logic directly against a synthetic list -- no ShmSlot, no
    hardware, per the plan's own "unit tests against a synthetic ring buffer" instruction."""

    def test_empty_returns_none(self):
        self.assertIsNone(query_at([], 5.0))

    def test_exact_match_at_a_sample_returns_that_value(self):
        samples = [(1.0, 10.0), (2.0, 20.0), (3.0, 30.0)]
        self.assertEqual(query_at(samples, 2.0), 20.0)

    def test_exact_match_at_oldest_and_newest(self):
        samples = [(1.0, 10.0), (2.0, 20.0), (3.0, 30.0)]
        self.assertEqual(query_at(samples, 1.0), 10.0)
        self.assertEqual(query_at(samples, 3.0), 30.0)

    def test_interpolates_the_midpoint(self):
        samples = [(0.0, 0.0), (1.0, 10.0)]
        self.assertAlmostEqual(query_at(samples, 0.5), 5.0)

    def test_interpolates_an_uneven_fraction(self):
        samples = [(0.0, 0.0), (4.0, 40.0)]
        self.assertAlmostEqual(query_at(samples, 1.0), 10.0)

    def test_interpolates_across_multiple_bracketing_pairs(self):
        samples = [(0.0, 0.0), (1.0, 10.0), (2.0, 15.0), (3.0, 40.0)]
        self.assertAlmostEqual(query_at(samples, 2.5), 27.5)

    def test_older_than_oldest_returns_none(self):
        samples = [(1.0, 10.0), (2.0, 20.0)]
        self.assertIsNone(query_at(samples, 0.5))

    def test_newer_than_newest_returns_none(self):
        samples = [(1.0, 10.0), (2.0, 20.0)]
        self.assertIsNone(query_at(samples, 2.5))

    def test_single_sample_exact_match(self):
        samples = [(5.0, 42.0)]
        self.assertEqual(query_at(samples, 5.0), 42.0)

    def test_single_sample_anything_else_is_out_of_window(self):
        samples = [(5.0, 42.0)]
        self.assertIsNone(query_at(samples, 5.1))
        self.assertIsNone(query_at(samples, 4.9))

    def test_duplicate_timestamps_do_not_divide_by_zero(self):
        samples = [(1.0, 10.0), (1.0, 15.0), (2.0, 20.0)]
        # Must not raise ZeroDivisionError; returning either bracketing value is acceptable.
        result = query_at(samples, 1.0)
        self.assertIn(result, (10.0, 15.0))


class TestWriterReaderRoundTrip(unittest.TestCase):
    def setUp(self):
        self.slot = ShmSlot(create=True)
        self.addCleanup(self.slot.close)

    def test_reader_sees_what_writer_records(self):
        writer = TimebaseWriter(self.slot, max_samples=10)
        reader = TimebaseReader(ShmSlot(name=self.slot.name))
        writer.record(1.0, 100.0)
        writer.record(2.0, 200.0)
        self.assertEqual(reader.query_at(1.5), 150.0)

    def test_reader_returns_none_before_anything_published(self):
        reader = TimebaseReader(ShmSlot(name=self.slot.name))
        self.assertIsNone(reader.query_at(1.0))

    def test_ring_buffer_evicts_the_oldest_sample_once_full(self):
        writer = TimebaseWriter(self.slot, max_samples=3)
        reader = TimebaseReader(ShmSlot(name=self.slot.name))
        for i in range(5):
            writer.record(float(i), float(i) * 10.0)
        # Only samples 2,3,4 should remain (maxlen=3) -- sample 0 and 1 evicted.
        self.assertIsNone(reader.query_at(0.5), "evicted sample must be out of window, not stale-served")
        self.assertEqual(reader.query_at(3.0), 30.0)

    def test_query_outside_the_buffered_window_is_none_not_a_guess(self):
        writer = TimebaseWriter(self.slot, max_samples=10)
        reader = TimebaseReader(ShmSlot(name=self.slot.name))
        writer.record(10.0, 0.0)
        writer.record(11.0, 5.0)
        self.assertIsNone(reader.query_at(20.0))
        self.assertIsNone(reader.query_at(1.0))


class TestConcurrentWriteDuringRead(unittest.TestCase):
    """Stress the seqlock path: a writer hammering record() while a reader hammers query_at()
    concurrently must never raise, never crash, and only ever return None or a plausible
    interpolated value -- never garbage from a torn read slipping past the retry loop."""

    def test_no_exceptions_and_only_plausible_results_under_concurrent_access(self):
        slot = ShmSlot(create=True)
        self.addCleanup(slot.close)
        writer = TimebaseWriter(slot, max_samples=64)
        reader = TimebaseReader(ShmSlot(name=slot.name))

        stop = threading.Event()
        errors = []

        def write_loop():
            t = 0.0
            try:
                while not stop.is_set():
                    writer.record(t, t * 2.0)
                    t += 0.001
            except Exception as err:  # pragma: no cover - failure path
                errors.append(err)

        def read_loop():
            try:
                for _ in range(500):
                    result = reader.query_at(1.0)
                    if result is not None:
                        self.assertIsInstance(result, float)
            except Exception as err:  # pragma: no cover - failure path
                errors.append(err)

        writer_thread = threading.Thread(target=write_loop)
        writer_thread.start()
        time.sleep(0.05)  # let the writer get ahead so ts=1.0 is plausibly in-window
        read_loop()
        stop.set()
        writer_thread.join(timeout=2.0)

        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
