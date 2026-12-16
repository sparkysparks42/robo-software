# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Forward cliff/obstacle classification tests. No hardware: classify_forward_hazard is pure.

These pin the shared classifier that BOTH the motion gate (`NavigationController.
_detect_proximity_hazard`) and the web FWD badge call. The point of the shared function is that the
badge cannot disagree with the gate, so a regression here is a regression in both at once.
"""

import os
import unittest

from config import PROXIMITY_EDGE_DISTANCE_CM, SCAN_STOP_DISTANCE_IN, SCAN_TURN_AWAY_MIN_DIFF_CM
from drivers.hazard import (
    HAZARD_CLIFF,
    HAZARD_OBSTACLE,
    HAZARD_SENSOR_ERROR,
    FloorGlitchFilter,
    classify_forward_hazard,
    classify_sensor_states,
    floor_sensor_errors,
    floor_sensor_fault,
)

STOP_CM = float(SCAN_STOP_DISTANCE_IN) * 2.54
EDGE_CM = float(PROXIMITY_EDGE_DISTANCE_CM)
MIN_DIFF = float(SCAN_TURN_AWAY_MIN_DIFF_CM)


def reading(distance_cm, valid=True):
    return {"distance_cm": float(distance_cm), "valid": bool(valid)}


def prox(left, right):
    return {"sensors": {"left": left, "right": right}}


def classify(sample):
    return classify_forward_hazard(sample, edge_distance_cm=EDGE_CM, stop_distance_cm=STOP_CM)


#: Comfortably between the obstacle stop distance and the cliff edge distance.
CLEAR_CM = (STOP_CM + EDGE_CM) / 2.0


class TestClear(unittest.TestCase):
    def test_normal_floor_is_clear(self):
        self.assertIsNone(classify(prox(reading(CLEAR_CM), reading(CLEAR_CM))))

    def test_missing_sample_is_not_a_hazard(self):
        """None means "no reading plumbed through", which callers handle separately. Only a live
        sensor reporting invalid counts as a cliff."""
        self.assertIsNone(classify(None))

    def test_absent_side_is_a_sensor_error_not_a_clear_floor(self):
        """A sensor missing from the sample (never came up, or dropped out) must not read as clear."""
        hazard = classify(prox(reading(CLEAR_CM), None))
        self.assertEqual(hazard["reason"], HAZARD_SENSOR_ERROR)
        self.assertEqual(hazard["side"], "right")


class TestCliff(unittest.TestCase):
    def test_floor_fell_away_on_one_side(self):
        hazard = classify(prox(reading(EDGE_CM + 5.0), reading(CLEAR_CM)))
        self.assertEqual(hazard["reason"], "cliff_left")
        self.assertEqual(hazard["side"], "left")
        self.assertAlmostEqual(hazard["threshold_cm"], EDGE_CM)

    def test_both_sides_reports_both(self):
        hazard = classify(prox(reading(EDGE_CM + 5.0), reading(EDGE_CM + 9.0)))
        self.assertEqual(hazard["reason"], "cliff_both")

    def test_invalid_reading_is_a_cliff_not_a_clear(self):
        """When in doubt about the floor, stop. This is also the tipped/lifted-robot case: the
        sensors are aimed at nothing useful, forward refuses, and that is correct."""
        hazard = classify(prox(reading(0.0, valid=False), reading(CLEAR_CM)))
        self.assertEqual(hazard["reason"], "cliff_left")

    def test_negative_distance_is_a_cliff(self):
        hazard = classify(prox(reading(CLEAR_CM), reading(-1.0)))
        self.assertEqual(hazard["reason"], "cliff_right")

    def test_cliff_wins_over_obstacle(self):
        """An edge is less recoverable than a bump, so it must be reported even when the other side
        is simultaneously blocked."""
        hazard = classify(prox(reading(EDGE_CM + 5.0), reading(1.0)))
        self.assertEqual(hazard["reason"], "cliff_left")


class TestObstacle(unittest.TestCase):
    def test_close_object_blocks(self):
        hazard = classify(prox(reading(CLEAR_CM), reading(STOP_CM - 1.0)))
        self.assertEqual(hazard["reason"], "obstacle_right")
        self.assertAlmostEqual(hazard["threshold_cm"], STOP_CM)

    def test_either_sensor_alone_blocks(self):
        """EITHER sensor is enough -- an obstacle rarely sits in both cones (measured 2026-08-03:
        of 14177 paired samples, 902 tripped both but 67 tripped exactly one)."""
        left_only = classify(prox(reading(STOP_CM - 1.0), reading(CLEAR_CM)))
        self.assertIsNotNone(left_only)
        assert left_only is not None
        self.assertEqual(left_only["reason"], "obstacle_left")

        right_only = classify(prox(reading(CLEAR_CM), reading(STOP_CM - 1.0)))
        self.assertIsNotNone(right_only)
        assert right_only is not None
        self.assertEqual(right_only["reason"], "obstacle_right")

    def test_reports_the_closer_side_when_both_are_blocked(self):
        hazard = classify(prox(reading(STOP_CM - 1.0), reading(STOP_CM - 4.0)))
        self.assertEqual(hazard["side"], "right", "the nearer obstacle is the one hit first")
        self.assertAlmostEqual(hazard["distance_cm"], STOP_CM - 4.0)

    def test_exactly_at_the_threshold_blocks(self):
        self.assertIsNotNone(classify(prox(reading(STOP_CM), reading(CLEAR_CM))))

    def test_just_past_the_threshold_is_clear(self):
        self.assertIsNone(classify(prox(reading(STOP_CM + 0.5), reading(CLEAR_CM))))


class TestPerSensorStates(unittest.TestCase):
    """The web floor readout. Per sensor, because left can be over an edge while right is blocked."""

    def states(self, sample):
        return classify_sensor_states(sample, edge_distance_cm=EDGE_CM, stop_distance_cm=STOP_CM)

    def test_normal_floor_reports_distance_and_ok(self):
        s = self.states(prox(reading(CLEAR_CM), reading(CLEAR_CM)))
        self.assertEqual(s["left"]["state"], "ok")
        self.assertEqual(s["right"]["state"], "ok")
        self.assertAlmostEqual(s["left"]["distance_cm"], CLEAR_CM)
        self.assertTrue(s["left"]["valid"])

    def test_each_side_is_classified_independently(self):
        s = self.states(prox(reading(EDGE_CM + 5.0), reading(STOP_CM - 2.0)))
        self.assertEqual(s["left"]["state"], "cliff")
        self.assertEqual(s["right"]["state"], "obstacle")

    def test_invalid_reading_is_cliff_and_stays_invalid(self):
        """Drives BOTH the word and the colour: state cliff, valid False -> red 'CLIFF'."""
        s = self.states(prox(reading(0.0, valid=False), reading(CLEAR_CM)))
        self.assertEqual(s["left"]["state"], "cliff")
        self.assertFalse(s["left"]["valid"])

    def test_missing_sensor_is_unknown_not_ok(self):
        s = self.states(prox(reading(CLEAR_CM), None))
        self.assertEqual(s["right"]["state"], "unknown")

    def test_no_sample_reports_both_unknown(self):
        s = self.states(None)
        self.assertEqual(s["left"]["state"], "unknown")
        self.assertEqual(s["right"]["state"], "unknown")

    def test_readout_agrees_with_the_gate(self):
        """The reason both live in drivers/hazard.py: whenever the gate calls a hazard, the matching
        sensor must not be showing a reassuring distance."""
        for sample in (
            prox(reading(EDGE_CM + 5.0), reading(CLEAR_CM)),
            prox(reading(CLEAR_CM), reading(STOP_CM - 1.0)),
            prox(reading(0.0, valid=False), reading(CLEAR_CM)),
        ):
            hazard = classify(sample)
            self.assertIsNotNone(hazard)
            side = hazard["side"]
            side = "left" if side == "both" else side
            self.assertIn(self.states(sample)[side]["state"], (HAZARD_CLIFF, HAZARD_OBSTACLE))


class TestSharedWithTheMotionGate(unittest.TestCase):
    """The whole reason this module exists: one implementation, two callers.

    Read as TEXT, never imported -- `navigation.controller` pulls gpiozero/envoy and cannot load on
    a dev box, which is the same constraint that keeps `drivers/tilt.py` dependency-free.
    """

    def _source(self, relative_path):
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), relative_path)
        with open(path, "r", encoding="utf-8") as handle:
            return handle.read()

    def test_manual_arc_arms_the_forward_gate(self):
        """`robo arc` was the ONE ungated forward path on the robot (found 2026-08-03).

        robotArcDistance defaults to safety=False, and run_primitive_arc omitted the argument, so a
        manual forward arc would drive into an obstacle either floor sensor could see. Every other
        forward path is gated: robotDriveDistance hardcodes safety=True, jog goes through
        forwardDrive, and the escape ladder passes safety=(inches > 0.0). Reverse arcs stay ungated
        on purpose -- both sensors face forward.
        """
        source = self._source(os.path.join("navigation", "runtime.py"))
        body = source.split("def run_primitive_arc", 1)[1].split("\ndef ", 1)[0]
        self.assertIn("robotArcDistance", body)
        self.assertIn(
            "safety=(float(inches) > 0.0)",
            body,
            "run_primitive_arc must arm the forward gate; omitting safety= defaults it to False",
        )

    def test_controller_delegates_rather_than_reimplementing(self):
        """If someone inlines the classification back into the controller, the web badge silently
        starts lying at the next threshold change."""
        source = self._source(os.path.join("navigation", "controller.py"))
        body = source.split("def _detect_proximity_hazard", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("classify_forward_hazard", body)
        self.assertNotIn("def is_edge", body, "classification was inlined back into the gate")
        self.assertNotIn("def is_obstacle", body, "classification was inlined back into the gate")

    def test_safety_stop_brakes_rather_than_coasts(self):
        """2026-08-01: the safety-stop path coasted while three other stop paths already braked.
        Detection had ~10cm of standoff; the coast ate it, so a jog into a wall kept going after the
        gate fired. If this regresses, the robot silently stops taking longer to stop."""
        source = self._source(os.path.join("navigation", "controller.py"))
        block = source.split("if hazard is not None:", 1)[1].split("continue", 1)[0]
        self.assertIn("_force_stop_motors(brake=True, safety=True)", block)

    def test_gate_fails_closed_on_missing_or_stale_proximity(self):
        """No data must mean STOP, not go. Before this, `prox is None` returned "no hazard" and a
        stale cached FLOOR reading (~22cm = clear) could authorise driving into a wall."""
        source = self._source(os.path.join("navigation", "controller.py"))
        body = source.split("def _detect_proximity_hazard", 1)[1].split("\n    def ", 1)[0]
        self.assertIn("proximity_stale", body)
        self.assertIn("PROXIMITY_MAX_AGE_SEC", body)

    def _velocity_ramp_code(self):
        """Body of _velocity_ramp_scale with the docstring stripped -- the docstring NAMES the trap
        it avoids, so matching against it would pass for the wrong reason."""
        source = self._source(os.path.join("navigation", "controller.py"))
        body = source.split("def _velocity_ramp_scale", 1)[1].split("\n    def ", 1)[0]
        return body.split('"""')[2] if body.count('"""') >= 2 else body

    def test_velocity_ramp_does_not_key_off_the_ttl_timestamp(self):
        """THE trap for the jog accel ramp. `_active_started_ts` is reset by every keepalive to
        renew the TTL lease, so a ramp keyed to it restarts every 150ms and never climbs -- the
        robot would crawl at the ramp floor forever while the button is held. Same shape as
        test_max_hold_is_not_restarted_by_a_still_held_button."""
        code = self._velocity_ramp_code()
        self.assertIn("_velocity_ramp_started_ts", code)
        self.assertNotIn("_active_started_ts", code)

    def test_velocity_ramp_has_no_decel_leg(self):
        """Accel only. Every way a velocity command ends -- release, TTL, hold cap, hazard -- is a
        stop that must be immediate, and the deadman is the whole safety story for jog."""
        code = self._velocity_ramp_code()
        for decel_hint in ("ramp_down", "decel", "VELOCITY_RAMP_DOWN"):
            self.assertNotIn(decel_hint, code)

    def test_web_badge_uses_the_same_classifier(self):
        source = self._source(os.path.join("web", "server.py"))
        self.assertIn("from drivers.hazard import classify_sensor_states", source)

    def test_hazard_module_does_not_import_navigation(self):
        """Same rule as drivers/tilt.py: a pure classifier must stay importable without hardware."""
        source = self._source(os.path.join("drivers", "hazard.py"))
        self.assertNotIn("import navigation", source)
        self.assertNotIn("from config", source)



class TurnAwayFromTheNearerSideTest(unittest.TestCase):
    """Roam-loop turn direction from the RELATIVE floor readings (2026-08-04).

    An obstacle met at an angle can sit above both downward beams and trip neither threshold, while
    still making one sensor read consistently nearer. The roam loop used to turn a fixed direction
    in that case and would sometimes turn INTO the thing it had just stopped for.

    Convention: +deg = CW = right.
    """

    def sign(self, left_cm, right_cm, **kw):
        from navigation.runtime import turn_away_sign

        return turn_away_sign(reading(left_cm, **kw), reading(right_cm), MIN_DIFF)

    def test_nearer_on_the_left_turns_right(self):
        self.assertEqual(self.sign(10.0, 25.0), 1)

    def test_nearer_on_the_right_turns_left(self):
        self.assertEqual(self.sign(25.0, 10.0), -1)

    def test_a_tie_abstains(self):
        """Below the threshold the two are effectively equal, and a coin flip is worse than the
        caller's existing default."""
        self.assertEqual(self.sign(22.0, 22.5), 0)

    def test_invalid_reading_abstains(self):
        self.assertEqual(self.sign(10.0, 25.0, valid=False), 0)

    def test_missing_sensor_abstains(self):
        from navigation.runtime import turn_away_sign

        self.assertEqual(turn_away_sign(None, reading(25.0), MIN_DIFF), 0)


class TieBreakAlternatesTest(unittest.TestCase):
    """A tie used to turn right every time, so a robot nosed squarely into something could turn
    right into it repeatedly -- the random turn AMOUNT varied the angle but never the side."""

    def test_alternates_each_time(self):
        from navigation.runtime import tie_break_turn_sign

        state = {}
        signs = [tie_break_turn_sign(state) for _ in range(4)]
        self.assertEqual(signs, [1, -1, 1, -1])

    def test_never_returns_zero(self):
        from navigation.runtime import tie_break_turn_sign

        state = {}
        for _ in range(6):
            self.assertIn(tie_break_turn_sign(state), (1, -1))


class HazardTurnAwayFromTheSideTest(unittest.TestCase):
    """`hazard_turn_deg`, the turn scan and explore make after a hazard stop. +deg = CW = right."""

    def turn(self, side, left=None, right=None, state=None):
        from navigation.runtime import hazard_turn_deg

        return hazard_turn_deg("test", "edge", side, left, right, {} if state is None else state)

    def test_left_hazard_turns_right(self):
        self.assertGreater(self.turn("left"), 0.0)

    def test_right_hazard_turns_left(self):
        self.assertLess(self.turn("right"), 0.0)

    def test_amount_is_base_plus_random_spread(self):
        from config import PROXIMITY_EDGE_TURN_DEG, PROXIMITY_EDGE_TURN_RANDOM_DEG

        for _ in range(20):
            deg = abs(self.turn("right"))
            self.assertGreaterEqual(deg, PROXIMITY_EDGE_TURN_DEG)
            self.assertLessEqual(deg, PROXIMITY_EDGE_TURN_DEG + PROXIMITY_EDGE_TURN_RANDOM_DEG)

    def test_both_turns_away_from_the_nearer_side(self):
        self.assertGreater(self.turn("both", reading(10.0), reading(25.0)), 0.0)

    def test_both_with_a_tie_alternates(self):
        state = {}
        signs = [self.turn("both", reading(22.0), reading(22.0), state) > 0.0 for _ in range(2)]
        self.assertNotEqual(signs[0], signs[1])


def failed():
    """A failed read, as both sensor backends publish it."""
    return {"distance_cm": -1.0, "valid": False, "status": -1}


class TestSensorError(unittest.TestCase):
    def test_failed_read_is_a_sensor_error_not_a_cliff(self):
        hazard = classify(prox(failed(), reading(CLEAR_CM)))
        self.assertEqual(hazard["reason"], HAZARD_SENSOR_ERROR)
        self.assertEqual(hazard["side"], "left")
        self.assertEqual(hazard["detail"], "left read error")

    def test_sensor_error_wins_over_a_cliff(self):
        hazard = classify(prox(reading(EDGE_CM + 5.0), failed()))
        self.assertEqual(hazard["reason"], HAZARD_SENSOR_ERROR)
        self.assertEqual(hazard["side"], "right")

    def test_both_sides(self):
        self.assertEqual(classify(prox(failed(), failed()))["side"], "both")

    def test_invalid_reading_with_a_status_is_still_a_cliff(self):
        """A live sensor that sees no floor (range status >= 0) is a cliff, not a sensor error."""
        no_floor = {"distance_cm": EDGE_CM + 30.0, "valid": False, "status": 2}
        self.assertEqual(classify(prox(no_floor, reading(CLEAR_CM)))["reason"], "cliff_left")

    def test_single_sensor_shape_has_no_missing_side(self):
        self.assertEqual(floor_sensor_errors({"distance_cm": 20.0, "valid": True, "status": 0}), {})
        self.assertEqual(floor_sensor_errors({"sensor": "front", "status": -1}), {"front": "read error"})

    def test_display_shows_error(self):
        states = classify_sensor_states(
            prox(failed(), reading(CLEAR_CM)), edge_distance_cm=EDGE_CM, stop_distance_cm=STOP_CM
        )
        self.assertEqual(states["left"]["state"], "error")
        self.assertEqual(states["right"]["state"], "ok")


class TestFloorSensorFault(unittest.TestCase):
    def test_working_pair(self):
        self.assertIsNone(floor_sensor_fault(prox(reading(CLEAR_CM), reading(EDGE_CM + 5.0)), 0.05, 0.5))

    def test_no_data_and_stale(self):
        self.assertEqual(floor_sensor_fault(None, None, 0.5), "no data")
        self.assertEqual(floor_sensor_fault(prox(reading(CLEAR_CM), reading(CLEAR_CM)), 0.81, 0.5), "stale (0.81 s)")

    def test_per_side(self):
        self.assertEqual(floor_sensor_fault(prox(failed(), None), 0.05, 0.5), "left read error, right missing")


class TestFloorGlitchFilter(unittest.TestCase):
    def setUp(self):
        self.f = FloorGlitchFilter(0.15)
        self.good = prox(reading(22.0), reading(23.0))
        self.left_bad = prox(failed(), reading(23.0))

    def test_short_dropout_rides_on_the_last_good_reading(self):
        self.f.filter(self.good, 10.0)
        filtered, fault = self.f.filter(self.left_bad, 10.05)
        self.assertIsNone(fault)
        self.assertEqual(filtered["sensors"]["left"]["distance_cm"], 22.0)
        self.assertIsNone(classify(filtered))

    def test_dropout_past_the_window_is_a_fault(self):
        self.f.filter(self.good, 10.0)
        self.f.filter(self.left_bad, 10.05)
        filtered, fault = self.f.filter(self.left_bad, 10.25)
        self.assertEqual(fault, "left read error")
        self.assertEqual(filtered["sensors"]["left"]["status"], -1)  # the raw sample, not the cache

    def test_a_good_read_restarts_the_window(self):
        self.f.filter(self.good, 10.0)
        self.f.filter(self.left_bad, 10.05)
        self.f.filter(self.good, 10.10)
        self.assertIsNone(self.f.filter(self.left_bad, 10.20)[1])

    def test_no_good_reading_yet_is_a_fault_at_once(self):
        self.assertEqual(self.f.filter(self.left_bad, 10.0)[1], "left read error")

    def test_missing_side(self):
        self.f.filter(self.good, 10.0)
        self.assertIsNone(self.f.filter(prox(reading(22.0), None), 10.05)[1])
        self.assertEqual(self.f.filter(prox(reading(22.0), None), 10.25)[1], "right missing")

    def test_none_passes_through(self):
        self.assertEqual(self.f.filter(None, 10.0), (None, None))


if __name__ == "__main__":
    unittest.main(verbosity=2)
