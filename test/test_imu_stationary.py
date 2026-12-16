# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""StationaryGate unit tests (audits/2026-09-20-heading.md option 1). Pure math, no hardware --
same discipline as test/test_tilt.py, which this driver's dt-aware EMA/dwell shape is modeled on.
"""

import unittest

from drivers.imu_stationary import StationaryGate, bias_needs_recal

ONE_G_RAW = 16384.0  # default accel_lsb_per_g
GYRO_LSB = 131.0  # default gyro_lsb_per_dps


class TestSustainedQuiet(unittest.TestCase):
    def test_commits_stationary_only_after_enter_dwell(self):
        gate = StationaryGate(enter_dwell_sec=1.0, exit_dwell_sec=0.0, variance_tau_sec=0.3)
        # First sample only establishes the EMA baseline -- can never commit on it.
        gate.update(0, 0, ONE_G_RAW, 0, dt=0.0)
        self.assertFalse(gate.is_stationary())

        # Feed quiet samples for less than the dwell requirement.
        for _ in range(5):  # 5 * 0.1s = 0.5s < 1.0s dwell
            gate.update(0, 0, ONE_G_RAW, 0, dt=0.1)
        self.assertFalse(gate.is_stationary())

        # Keep going past the dwell requirement.
        for _ in range(10):  # another 1.0s
            gate.update(0, 0, ONE_G_RAW, 0, dt=0.1)
        self.assertTrue(gate.is_stationary())

    def test_single_out_of_threshold_sample_drops_immediately(self):
        gate = StationaryGate(enter_dwell_sec=0.0, exit_dwell_sec=0.0, variance_tau_sec=0.3)
        gate.update(0, 0, ONE_G_RAW, 0, dt=0.0)
        gate.update(0, 0, ONE_G_RAW, 0, dt=0.1)
        self.assertTrue(gate.is_stationary())

        # One sample of real motion (large gz jump) must drop it on the very next update.
        gate.update(0, 0, ONE_G_RAW, 50000, dt=0.1)
        self.assertFalse(gate.is_stationary())


class TestSlowDeliberateTurn(unittest.TestCase):
    def test_constant_rate_turn_never_commits_once_bias_is_known(self):
        # A perfectly smooth, constant-rate turn has ~zero variance -- indistinguishable from a
        # fixed offset by variance alone. This is the audit's explicit "critical false-
        # stationarity test": once a bias reference is available, the gate must ALSO reject this
        # via the corrected-rate-magnitude check, not just variance.
        gate = StationaryGate(enter_dwell_sec=0.0, exit_dwell_sec=0.0, variance_tau_sec=0.3, gyro_std_dps=0.05)
        turn_gz_raw = 5.0 * GYRO_LSB  # a constant, smooth 5 deg/s turn
        known_bias_raw = 0.0

        for _ in range(30):
            gate.update(0, 0, ONE_G_RAW, turn_gz_raw, dt=0.1, gz_bias_raw=known_bias_raw)

        self.assertFalse(gate.is_stationary())

    def test_bootstrap_mode_without_a_bias_reference_cannot_see_a_fixed_offset(self):
        # Documented, accepted limitation: with no bias estimate yet (gz_bias_raw=None, the
        # startup-calibration case), a perfectly constant signal -- whether it's a real fixed
        # sensor offset (the normal case) or, in principle, a perfectly smooth turn -- reads as
        # zero variance and is classified quiet. The audit's own option 1 specifies variance-only
        # detection for this phase; this test pins that specified behavior, not a general claim
        # that bootstrap is robust to a real turn.
        gate = StationaryGate(enter_dwell_sec=0.0, exit_dwell_sec=0.0, variance_tau_sec=0.3)
        constant_raw = 400.0  # an arbitrary fixed offset, unknown to the gate

        for _ in range(5):
            gate.update(0, 0, ONE_G_RAW, constant_raw, dt=0.1, gz_bias_raw=None)

        self.assertTrue(gate.is_stationary())


class TestAccelSpike(unittest.TestCase):
    def test_accel_norm_spike_blocks_commitment_even_with_quiet_gyro(self):
        gate = StationaryGate(enter_dwell_sec=0.5, exit_dwell_sec=0.0, variance_tau_sec=0.3, accel_std_g=0.02)
        gate.update(0, 0, ONE_G_RAW, 0, dt=0.0)
        for _ in range(3):
            gate.update(0, 0, ONE_G_RAW, 0, dt=0.1)
        self.assertFalse(gate.is_stationary())  # not enough dwell yet either way

        # A bump/carry: accel norm jumps well off 1g for a few samples.
        for _ in range(3):
            gate.update(6000, 6000, ONE_G_RAW, 0, dt=0.1)
        self.assertFalse(gate.is_stationary())

        # Settle back down (the EMA itself needs a few tau's worth of samples to recover from the
        # spike before variance reads low again) and let a full dwell of quiet accrue after that.
        for _ in range(20):  # 2.0s: several multiples of tau_sec=0.3 plus dwell_sec=0.5 margin
            gate.update(0, 0, ONE_G_RAW, 0, dt=0.1)
        self.assertTrue(gate.is_stationary())


class TestBiasNeedsRecalHelper(unittest.TestCase):
    def test_reads_the_flag_field(self):
        self.assertTrue(bias_needs_recal({"bias_needs_recal": True}))
        self.assertFalse(bias_needs_recal({"bias_needs_recal": False}))
        self.assertFalse(bias_needs_recal({}))
        self.assertFalse(bias_needs_recal(None))


if __name__ == "__main__":
    unittest.main()
