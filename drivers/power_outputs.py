# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

from robot_logging import get_logger

logger = get_logger("drivers/power_outputs")


class PowerOutputs:
    """FET outputs on the custom motor PCB (hardware/custom-hat-pcb.md: FAN1, FAN2, AUX5V, AUX3V3).
    Active-high gates with 100k pull-downs, so an output is off whenever this process isn't driving
    its pin. Every output starts OFF.

    `gpios` is config.POWER_OUTPUT_GPIOS ({name: BCM GPIO}); names are matched case-insensitively.
    Each pin is a gpiozero PWM output at `pwm_hz`: `set()` switches it fully on/off, `set_duty()`
    drives a fraction (the IR LEDs, drivers/ir_lights.py). An output whose pin can't be claimed is
    logged and left out rather than failing the rest.
    """

    def __init__(self, gpios, pwm_hz=1000):
        from gpiozero import PWMOutputDevice  # hardware-only import

        self._outputs = {}
        self._gpios = {}
        for name, gpio in (gpios or {}).items():
            key = str(name).lower()
            try:
                self._outputs[key] = PWMOutputDevice(int(gpio), initial_value=0, frequency=int(pwm_hz))
                self._gpios[key] = int(gpio)
            except Exception as err:
                logger.error("power output %s (GPIO%s) init failed: %s", key, gpio, err)
        if self._outputs:
            logger.info(
                "power outputs ready (all off): %s",
                ", ".join(f"{k}=GPIO{g}" for k, g in self._gpios.items()),
            )

    def names(self):
        return list(self._outputs)

    def set(self, name, on) -> bool:
        """Switch one output fully on or off. Returns False (and logs) for an unknown name."""
        return self.set_duty(name, 1.0 if on else 0.0)

    def set_duty(self, name, duty, log=True) -> bool:
        """Drive one output at `duty` (0..1). Returns False (and logs) for an unknown name. `log=False`
        skips the info line, for a caller that switches often (the IR probe)."""
        key = str(name).lower()
        out = self._outputs.get(key)
        if out is None:
            logger.warning(
                "power output %r unknown (configured: %s)", name, ", ".join(self._outputs) or "none"
            )
            return False
        duty = min(1.0, max(0.0, float(duty)))
        out.value = duty
        if not log:
            return True
        state = "ON" if duty >= 1.0 else "OFF" if duty <= 0.0 else f"{duty:.0%}"
        logger.info("power output %s (GPIO%s) -> %s", key, self._gpios[key], state)
        return True

    def states(self):
        return {name: bool(out.value) for name, out in self._outputs.items()}

    def close(self):
        for out in self._outputs.values():
            out.off()
            out.close()
        self._outputs = {}
        self._gpios = {}
