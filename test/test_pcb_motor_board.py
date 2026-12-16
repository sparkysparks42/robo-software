# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Custom motor PCB (hardware/custom-hat-pcb.md): MAX14870 EN/~FAULT handling and the FET outputs.

The EN tests pin the safety property the board relies on: the driver's EN line is never driven LOW
(bridge enabled) until a side is actually commanded, and every stop that isn't a brake leaves it
HIGH (tri-stated). gpiozero and the PWM backend are replaced with fakes that record every level
written, so "never low" is checked over the whole history, not just the final state.
"""

import unittest
from unittest.mock import patch

from config import OWW_COMMAND_POWER_OUTPUT
from drivers import max14870_motor
from drivers.ir_lights import OFF, ON, PROBE, IrLightController
from drivers.power_outputs import PowerOutputs
from test_injector import _parse_fifo_command


class _FakeOutput:
    instances: dict = {}

    def __init__(self, pin, initial_value=False, **kwargs):
        self.pin = int(pin)
        self.frequency = kwargs.get("frequency")
        self.history = [initial_value]
        self.closed = False
        _FakeOutput.instances[self.pin] = self

    @property
    def value(self):
        return self.history[-1]

    @value.setter
    def value(self, level):
        self.history.append(level)

    def on(self):
        self.value = True

    def off(self):
        self.value = False

    def close(self):
        self.closed = True


class _FakeInput:
    instances: dict = {}

    def __init__(self, pin, pull_up=None, active_state=None):
        self.pin = int(pin)
        self.pull_up = pull_up
        self.active_state = active_state
        self.is_active = False
        self.when_activated = None
        self.when_deactivated = None
        _FakeInput.instances[self.pin] = self


class _FakePwm:
    def __init__(self):
        self.duty = []

    def change_duty_cycle(self, duty_pct):
        self.duty.append(duty_pct)


EN_LEFT, EN_RIGHT, FAULT_LEFT, FAULT_RIGHT = 4, 8, 25, 26


class _PcbDriverTest(unittest.TestCase):
    def setUp(self):
        _FakeOutput.instances = {}
        _FakeInput.instances = {}
        patches = [
            patch("drivers.max14870_motor.DigitalOutputDevice", _FakeOutput),
            patch("drivers.max14870_motor.DigitalInputDevice", _FakeInput),
            patch("drivers.max14870_motor._build_pwm_channel", side_effect=lambda **_: _FakePwm()),
            patch("drivers.max14870_motor.MOTOR_LEFT_EN_GPIO", EN_LEFT),
            patch("drivers.max14870_motor.MOTOR_RIGHT_EN_GPIO", EN_RIGHT),
            patch("drivers.max14870_motor.MOTOR_LEFT_FAULT_GPIO", FAULT_LEFT),
            patch("drivers.max14870_motor.MOTOR_RIGHT_FAULT_GPIO", FAULT_RIGHT),
            patch("drivers.max14870_motor.DEBUG_MOTOR_LOG", False),
        ]
        for p in patches:
            p.start()
            self.addCleanup(p.stop)
        self.driver = max14870_motor.Max14870MotorDriver()

    def en(self, pin):
        return _FakeOutput.instances[pin]


class TestEnableLine(_PcbDriverTest):
    def test_construction_never_enables_either_driver(self):
        for pin in (EN_LEFT, EN_RIGHT):
            self.assertEqual(self.en(pin).history[0], True, "EN must be created HIGH (driver off)")
            self.assertNotIn(False, self.en(pin).history, "EN went LOW during construction")

    def test_driving_one_side_enables_only_that_side(self):
        self.driver.set_motor(max14870_motor.L_MTR, 0.5)
        self.assertFalse(self.en(EN_LEFT).value)
        self.assertNotIn(False, self.en(EN_RIGHT).history)

    def test_coast_stop_disables_and_brake_stop_enables(self):
        self.driver.drive(0.5, -0.5)
        self.driver.stop()
        self.assertTrue(self.en(EN_LEFT).value)
        self.assertTrue(self.en(EN_RIGHT).value)
        # Brake needs the bridge enabled at PWM 0 (both outputs low).
        self.driver.stop(brake=True)
        self.assertFalse(self.en(EN_LEFT).value)
        self.assertFalse(self.en(EN_RIGHT).value)
        self.assertEqual(self.driver.pwm_left.duty[-1], 0)
        self.assertEqual(self.driver.pwm_right.duty[-1], 0)


class TestDirInvert(_PcbDriverTest):
    def dir_level(self, side):
        return _FakeOutput.instances[
            {"left": max14870_motor.MOTOR_LEFT_DIR_GPIO, "right": max14870_motor.MOTOR_RIGHT_DIR_GPIO}[side]
        ].value

    def test_forward_drives_dir_high_by_default(self):
        self.driver.drive(0.5, 0.5)
        self.assertTrue(self.dir_level("left"))
        self.assertTrue(self.dir_level("right"))

    def test_invert_flips_only_that_side(self):
        with patch("drivers.max14870_motor.MOTOR_RIGHT_DIR_INVERT", True):
            self.driver.drive(0.5, 0.5)
            self.assertTrue(self.dir_level("left"))
            self.assertFalse(self.dir_level("right"))
            self.driver.drive(-0.5, -0.5)
            self.assertFalse(self.dir_level("left"))
            self.assertTrue(self.dir_level("right"))
        self.assertEqual(self.driver.pwm_right.duty[-1], 50.0 * max14870_motor.MOTOR_RIGHT_SCALE)


class TestFaultLines(_PcbDriverTest):
    def test_fault_inputs_rely_on_the_board_pull_up_and_read_active_low(self):
        for pin in (FAULT_LEFT, FAULT_RIGHT):
            fault = _FakeInput.instances[pin]
            self.assertIsNone(fault.pull_up)
            self.assertFalse(fault.active_state)
            self.assertIsNotNone(fault.when_activated)

    def test_faults_reports_each_side(self):
        self.assertEqual(self.driver.faults(), {"left": False, "right": False})
        _FakeInput.instances[FAULT_RIGHT].is_active = True
        self.assertEqual(self.driver.faults(), {"left": False, "right": True})

    def test_unwired_fault_lines_read_clear(self):
        with patch("drivers.max14870_motor.MOTOR_LEFT_FAULT_GPIO", None), patch(
            "drivers.max14870_motor.MOTOR_RIGHT_FAULT_GPIO", None
        ):
            driver = max14870_motor.Max14870MotorDriver()
        self.assertIsNone(driver.fault_left)
        self.assertEqual(driver.faults(), {"left": False, "right": False})


class TestPowerOutputs(unittest.TestCase):
    GPIOS = {"fan1": 24, "fan2": 17, "aux5v": 12, "aux3v3": 13}

    def setUp(self):
        _FakeOutput.instances = {}
        p = patch("gpiozero.PWMOutputDevice", _FakeOutput)
        p.start()
        self.addCleanup(p.stop)

    def test_every_output_starts_off(self):
        outputs = PowerOutputs(self.GPIOS)
        self.assertEqual(sorted(outputs.names()), sorted(self.GPIOS))
        for pin in self.GPIOS.values():
            self.assertEqual(_FakeOutput.instances[pin].history, [0])
            self.assertEqual(_FakeOutput.instances[pin].frequency, 1000)

    def test_set_duty_drives_a_fraction_and_clamps(self):
        outputs = PowerOutputs(self.GPIOS)
        self.assertTrue(outputs.set_duty("fan1", 0.5))
        self.assertEqual(_FakeOutput.instances[24].value, 0.5)
        outputs.set_duty("fan1", 1.7)
        self.assertEqual(_FakeOutput.instances[24].value, 1.0)
        self.assertFalse(outputs.set_duty("nope", 0.5))

    def test_set_switches_only_the_named_output(self):
        outputs = PowerOutputs(self.GPIOS)
        self.assertTrue(outputs.set("FAN2", True))
        self.assertEqual(
            outputs.states(), {"fan1": False, "fan2": True, "aux5v": False, "aux3v3": False}
        )
        self.assertTrue(outputs.set("fan2", False))
        self.assertFalse(_FakeOutput.instances[17].value)

    def test_unknown_name_is_refused(self):
        outputs = PowerOutputs(self.GPIOS)
        self.assertFalse(outputs.set("fan3", True))
        self.assertNotIn(True, [v for v in outputs.states().values()])

    def test_close_turns_everything_off(self):
        outputs = PowerOutputs(self.GPIOS)
        outputs.set("aux5v", True)
        outputs.close()
        self.assertFalse(_FakeOutput.instances[12].value)
        self.assertTrue(_FakeOutput.instances[12].closed)
        self.assertEqual(outputs.names(), [])


class _FakeOutputs:
    def __init__(self):
        self.duty = {"ir1": 0.0, "ir2": 0.0}

    def set_duty(self, name, duty, log=True):
        self.duty[name] = duty
        return True


class TestIrLights(unittest.TestCase):
    def setUp(self):
        self.outputs = _FakeOutputs()
        self.ir = IrLightController(
            self.outputs, ("ir1", "ir2"), duty=0.5, dark_level=25, light_level=45,
            hold_sec=2, recheck_sec=30, settle_sec=0.3, probe_timeout_sec=2,
        )

    def lit(self):
        return set(self.outputs.duty.values())

    def test_dark_must_hold_before_turning_on(self):
        self.ir.tick(0.0, 10, 0.0)
        self.ir.tick(1.0, 10, 1.0)
        self.assertEqual(self.ir.state, OFF)
        self.ir.tick(1.5, 60, 1.5)  # a bright frame restarts the wait
        self.ir.tick(3.0, 10, 3.0)
        self.ir.tick(4.9, 10, 4.9)
        self.assertEqual(self.ir.state, OFF)
        self.ir.tick(5.0, 10, 5.0)
        self.assertEqual(self.ir.state, ON)
        self.assertEqual(self.lit(), {0.5})

    def test_no_vision_data_keeps_them_off(self):
        for t in range(10):
            self.ir.tick(float(t), None, None)
        self.assertEqual(self.ir.state, OFF)

    def test_wake_starts_off_and_waits_for_darkness(self):
        self._turn_on()
        self.ir.suspend()
        self.ir.resume(100.0)
        self.assertEqual(self.ir.state, OFF)
        self.assertEqual(self.lit(), {0.0})
        self.ir.tick(100.0, 10, 100.0)
        self.ir.tick(101.9, 10, 101.9)
        self.assertEqual(self.ir.state, OFF)
        self.ir.tick(102.0, 10, 102.0)
        self.assertEqual(self.ir.state, ON)

    def _turn_on(self):
        self.ir.tick(0.0, 10, 0.0)
        self.ir.tick(2.0, 10, 2.0)
        self.assertEqual(self.ir.state, ON)

    def test_bright_frames_while_on_do_not_turn_them_off(self):
        self._turn_on()
        self.ir.tick(10.0, 200, 10.0)  # the LEDs lighting the scene
        self.assertEqual(self.ir.state, ON)

    def test_probe_turns_off_in_a_lit_room(self):
        self._turn_on()
        self.ir.tick(32.0, 200, 32.0)
        self.assertEqual(self.ir.state, PROBE)
        self.assertEqual(self.lit(), {0.0})
        self.ir.tick(32.1, 200, 31.9)  # captured before the LEDs went off: ignored
        self.assertEqual(self.ir.state, PROBE)
        self.ir.tick(32.4, 80, 32.35)
        self.assertEqual(self.ir.state, OFF)
        self.assertEqual(self.lit(), {0.0})

    def test_probe_in_a_dark_room_turns_them_back_on(self):
        self._turn_on()
        self.ir.tick(32.0, 200, 32.0)
        self.ir.tick(32.4, 12, 32.35)
        self.assertEqual(self.ir.state, ON)
        self.assertEqual(self.lit(), {0.5})

    def test_probe_without_a_new_frame_times_out_back_on(self):
        self._turn_on()
        self.ir.tick(32.0, 200, 32.0)
        self.ir.tick(33.0, 200, 32.0)
        self.assertEqual(self.ir.state, PROBE)
        self.ir.tick(34.0, 200, 32.0)
        self.assertEqual(self.ir.state, ON)
        self.assertEqual(self.lit(), {0.5})


class TestPowerOutputCommandParsing(unittest.TestCase):
    def test_name_and_state(self):
        self.assertEqual(_parse_fifo_command("OUTPUT FAN1 ON"), (OWW_COMMAND_POWER_OUTPUT, ("fan1", True)))
        self.assertEqual(_parse_fifo_command("output:aux3v3 off"), (OWW_COMMAND_POWER_OUTPUT, ("aux3v3", False)))
        # `robo laser on` sends this token.
        self.assertEqual(_parse_fifo_command("OUTPUT laser on"), (OWW_COMMAND_POWER_OUTPUT, ("laser", True)))

    def test_malformed_is_unparseable(self):
        for text in ("OUTPUT", "OUTPUT fan1", "OUTPUT fan1 maybe", "OUTPUT fan-1 on"):
            self.assertIsNone(_parse_fifo_command(text), text)


if __name__ == "__main__":
    unittest.main()
