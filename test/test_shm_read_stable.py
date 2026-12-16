# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""ShmSlot.read_stable(): a reader that keeps landing mid-write gets the newest stable value instead of None,
and SensorHubProxy uses it (forgetting it when the I2C child is replaced)."""

import unittest

from procs.shm_slot import _HEADER, ShmSlot


def _hold_mid_write(slot):
    seq, length = _HEADER.unpack_from(slot._buf, 0)
    _HEADER.pack_into(slot._buf, 0, seq | 1, length)  # odd seq: the writer is mid-update


class ReadStableTest(unittest.TestCase):
    def setUp(self):
        self.slot = ShmSlot(create=True)

    def tearDown(self):
        self.slot.close()

    def test_nothing_published_is_none_even_with_a_last(self):
        self.assertIsNone(self.slot.read_stable({"old": 1}))

    def test_stable_read_returns_the_new_value(self):
        self.slot.publish({"v": 2})
        self.assertEqual(self.slot.read_stable({"v": 1}), {"v": 2})

    def test_mid_write_returns_last(self):
        self.slot.publish({"v": 2})
        _hold_mid_write(self.slot)
        self.assertIsNone(self.slot.read())
        self.assertEqual(self.slot.read_stable({"v": 1}), {"v": 1})


class AttachSizeTest(unittest.TestCase):
    def test_an_attach_checks_against_the_created_size(self):
        # The vision frame slot is created at 1 MB; a 256 KB default on the attaching side dropped big JPEGs.
        writer_side = ShmSlot(create=True, size=1048576)
        self.addCleanup(writer_side.close)
        attached = ShmSlot(name=writer_side.name)
        self.addCleanup(attached.close)
        blob = b"x" * 400_000
        self.assertTrue(attached.publish({"jpeg": blob}))
        self.assertEqual(writer_side.read(), {"jpeg": blob})
        self.assertFalse(attached.publish({"jpeg": b"x" * 1_100_000}))

    def test_default_created_size_is_unchanged(self):
        slot = ShmSlot(create=True)
        self.addCleanup(slot.close)
        self.assertFalse(slot.publish(b"x" * 300_000))
