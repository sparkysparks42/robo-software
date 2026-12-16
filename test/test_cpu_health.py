# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest

from cpu_health import decode_throttled, format_cpu_status, get_cpu_status


class DecodeThrottledTest(unittest.TestCase):
    def test_none_raw_is_all_false(self):
        bits = decode_throttled(None)
        self.assertTrue(all(v is False for v in bits.values()))

    def test_zero_is_all_false(self):
        bits = decode_throttled(0x0)
        self.assertTrue(all(v is False for v in bits.values()))

    def test_under_voltage_now_bit(self):
        bits = decode_throttled(0x1)
        self.assertTrue(bits["under_voltage_now"])
        self.assertFalse(bits["throttled_now"])

    def test_occurred_bits_are_high_range(self):
        # 0x50005 == under_voltage_now | throttled_now | under_voltage_occurred | throttled_occurred
        bits = decode_throttled(0x50005)
        self.assertTrue(bits["under_voltage_now"])
        self.assertTrue(bits["throttled_now"])
        self.assertTrue(bits["under_voltage_occurred"])
        self.assertTrue(bits["throttled_occurred"])
        self.assertFalse(bits["freq_capped_now"])
        self.assertFalse(bits["temp_limit_occurred"])

    def test_all_bits_present_in_output(self):
        bits = decode_throttled(0)
        expected = {
            "under_voltage_now",
            "freq_capped_now",
            "throttled_now",
            "temp_limit_now",
            "under_voltage_occurred",
            "freq_capped_occurred",
            "throttled_occurred",
            "temp_limit_occurred",
        }
        self.assertEqual(set(bits.keys()), expected)


class FormatCpuStatusTest(unittest.TestCase):
    def test_none_status_is_empty_string(self):
        self.assertEqual(format_cpu_status(None), "")

    def test_formats_temp_and_flags(self):
        status = {
            "temp_c": 52.345,
            "under_voltage_now": True,
            "freq_capped_now": False,
            "throttled_now": True,
            "temp_limit_now": False,
        }
        out = format_cpu_status(status)
        self.assertIn("52.3", out)
        self.assertIn("uv=1", out)
        self.assertIn("cap=0", out)
        self.assertIn("throttle=1", out)
        self.assertIn("templim=0", out)

    def test_missing_temp_renders_as_unknown(self):
        out = format_cpu_status({"temp_c": None})
        self.assertIn("temp=?C", out)


class GetCpuStatusTest(unittest.TestCase):
    def test_returns_expected_keys_on_real_hardware_or_dev_box(self):
        # Dependency-free by design: this must not raise even without vcgencmd/thermal_zone0
        # present (e.g. a dev box), same discipline as gc_probe.py.
        status = get_cpu_status()
        for key in (
            "temp_c",
            "throttled_raw",
            "under_voltage_now",
            "freq_capped_now",
            "throttled_now",
            "temp_limit_now",
            "under_voltage_occurred",
            "freq_capped_occurred",
            "throttled_occurred",
            "temp_limit_occurred",
        ):
            self.assertIn(key, status)


if __name__ == "__main__":
    unittest.main()
