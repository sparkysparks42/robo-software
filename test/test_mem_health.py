# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest
from unittest.mock import patch

from mem_health import format_mem_status, get_mem_status, read_meminfo_kb


class ReadMeminfoKbTest(unittest.TestCase):
    def test_returns_expected_keys_on_real_hardware_or_dev_box(self):
        # Dependency-free by design: this must not raise even if /proc/meminfo is somehow
        # unreadable, same discipline as cpu_health.py.
        meminfo = read_meminfo_kb()
        self.assertIsNotNone(meminfo)
        self.assertIn("MemTotal", meminfo)

    def test_missing_file_returns_none(self):
        with patch("mem_health.MEMINFO_PATH", "/nonexistent/meminfo"):
            self.assertIsNone(read_meminfo_kb())


class GetMemStatusTest(unittest.TestCase):
    def test_computes_used_percent_from_available(self):
        with patch(
            "mem_health.read_meminfo_kb",
            return_value={"MemTotal": 1000, "MemFree": 100, "MemAvailable": 400},
        ):
            status = get_mem_status()
        self.assertAlmostEqual(status["total_mb"], 1000 / 1024.0)
        self.assertAlmostEqual(status["available_mb"], 400 / 1024.0)
        self.assertAlmostEqual(status["free_mb"], 100 / 1024.0)
        self.assertAlmostEqual(status["used_mb"], 600 / 1024.0)
        self.assertAlmostEqual(status["used_percent"], 60.0)

    def test_falls_back_to_memfree_when_memavailable_absent(self):
        with patch("mem_health.read_meminfo_kb", return_value={"MemTotal": 1000, "MemFree": 250}):
            status = get_mem_status()
        self.assertAlmostEqual(status["available_mb"], 250 / 1024.0)
        self.assertAlmostEqual(status["used_percent"], 75.0)

    def test_unreadable_meminfo_returns_none_fields(self):
        with patch("mem_health.read_meminfo_kb", return_value=None):
            status = get_mem_status()
        for key in ("total_mb", "available_mb", "free_mb", "used_mb", "used_percent"):
            self.assertIsNone(status[key])


class FormatMemStatusTest(unittest.TestCase):
    def test_none_status_is_empty_string(self):
        self.assertEqual(format_mem_status(None), "")

    def test_formats_percent_and_sizes(self):
        status = {"used_percent": 57.74, "available_mb": 1634.16, "total_mb": 3867.8}
        out = format_mem_status(status)
        self.assertIn("57.7", out)
        self.assertIn("1634", out)
        self.assertIn("3868", out)

    def test_missing_percent_renders_as_unknown(self):
        out = format_mem_status({"used_percent": None, "available_mb": None, "total_mb": None})
        self.assertIn("used=?%", out)


if __name__ == "__main__":
    unittest.main()
