# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""web/server.py's optical flow block on /imu: whether the pose's travel comes from flow, and its surface quality
(the page's FLOW tooltip and SQUAL)."""

import unittest

from config import OPTICAL_FLOW_MIN_SQUAL, OPTICAL_FLOW_RESUME_SQUAL, WEB_HAZARD_STALE_SEC
from web.server import _flow_payload


class _Hub:
    def __init__(self, *, enabled=True, squal=150, age=0.01):
        self.enabled = enabled
        self.squal = squal
        self.age = age

    def optical_flow_state(self):
        return {"enabled": True, "up": True} if self.enabled else None

    def latest_optical_flow(self):
        return None if self.age is None else {"squal": self.squal}

    def latest_optical_flow_age_sec(self):
        return self.age


class _Estimator:
    def __init__(self, *, ok=True, for_travel=True):
        self.state = {"present": True, "ok": ok, "for_travel": for_travel}

    def flow_state(self):
        return dict(self.state)


class FlowPayloadTest(unittest.TestCase):
    def test_used_with_quality(self):
        self.assertEqual(_flow_payload(_Hub(squal=155), _Estimator()), {"flow": {
            "used": True, "for_travel": True, "squal": 155, "min_squal": OPTICAL_FLOW_MIN_SQUAL,
            "resume_squal": OPTICAL_FLOW_RESUME_SQUAL,
        }})

    def test_bad_data_is_unused_with_odometry_on(self):
        flow = _flow_payload(_Hub(squal=8), _Estimator(ok=False))["flow"]
        self.assertFalse(flow["used"])
        self.assertTrue(flow["for_travel"])
        self.assertEqual(flow["squal"], 8)

    def test_odometry_switch_off_is_unused(self):
        flow = _flow_payload(_Hub(), _Estimator(for_travel=False))["flow"]
        self.assertFalse(flow["used"])
        self.assertFalse(flow["for_travel"])

    def test_stale_or_missing_sample_has_no_quality(self):
        self.assertIsNone(_flow_payload(_Hub(age=WEB_HAZARD_STALE_SEC + 1.0), _Estimator())["flow"]["squal"])
        self.assertIsNone(_flow_payload(_Hub(age=None), _Estimator())["flow"]["squal"])

    def test_no_estimator_is_unused(self):
        self.assertFalse(_flow_payload(_Hub(), None)["flow"]["used"])

    def test_nothing_without_the_sensor_enabled(self):
        self.assertEqual(_flow_payload(_Hub(enabled=False), _Estimator()), {})
        self.assertEqual(_flow_payload(None, _Estimator()), {})
        self.assertEqual(_flow_payload(object(), _Estimator()), {})  # a hub with no flow support


if __name__ == "__main__":
    unittest.main()
