#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""
GPIO damage/continuity test.

Drives every general-purpose GPIO on the 40-pin header HIGH/LOW together as
a 1 Hz square wave (0.5s high, 0.5s low), forever, so each pin can be probed
with a meter/scope/logic analyzer while it runs. Ctrl+C to stop (drives
every pin low and releases it on the way out).

The Pi is assumed to be fully disconnected for this test (no motors,
sensors, or HAT attached) -- so pins this codebase normally treats as
reserved for a live subsystem (motor DIR/PWM, ToF XSHUT, the IMU interrupt
line that used to run through the now-removed Auto pHAT, the two pins
already suspected dead from an earlier scope test) are included on purpose:
the whole point of this script is to find out which pins are actually
faulty, not to assume the answer ahead of time.

Excluded regardless of what's attached, because they are not general-purpose
GPIO even with nothing plugged in: I2C1 (GPIO2/3, excluded per instruction),
the HAT EEPROM ID pins (GPIO0/1), and UART0 (GPIO14/15, enable_uart=1 is set
in boot config.txt so the kernel owns these).

Usage:
    systemctl --user stop robot.service   # avoid pin-claim contention
    ~/robot/robotenv/bin/python tools/gpio_toggle_test.py
"""

import argparse
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

from gpiozero import DigitalOutputDevice

# BCM GPIO -> what this codebase normally uses it for, printed for context
# only. None of these are excluded from the test.
NOTES = {
    5: "normally MOTOR_RIGHT_DIR_GPIO",
    6: "normally MOTOR_LEFT_DIR_GPIO",
    7: "normally IMU_INT_GPIO_LINE, ran through the now-removed Auto pHAT",
    12: "suspected dead -- prior scope test found this pin stuck low",
    13: "suspected dead -- prior scope test found this pin stuck low",
    16: "normally VL53L5CX_XSHUT_GPIO (8x8 ToF reset)",
    17: "old TB6612 FORWARD_RIGHT_PIN (board physically removed)",
    18: "normally MOTOR_LEFT hardware PWM (pwm-2chan overlay, ALT5)",
    19: "normally MOTOR_RIGHT hardware PWM (pwm-2chan overlay, ALT5)",
    20: "normally PROXIMITY_RIGHT_XSHUT_GPIO",
    21: "normally PROXIMITY_LEFT_XSHUT_GPIO",
    22: "old TB6612 STANDBY_PIN (board physically removed)",
    23: "interim MAX14870 software-PWM left pin (superseded by GPIO19)",
    24: "interim MAX14870 software-PWM right pin (superseded by GPIO18)",
    27: "old TB6612 REVERSE_RIGHT_PIN (board physically removed)",
}

EXCLUDED = {
    0: "ID_SD -- HAT EEPROM ID pin, not general-purpose GPIO",
    1: "ID_SC -- HAT EEPROM ID pin, not general-purpose GPIO",
    2: "I2C1 SDA -- excluded per instruction",
    3: "I2C1 SCL -- excluded per instruction",
    14: "UART0 TXD -- enable_uart=1 in boot config.txt, kernel owns this",
    15: "UART0 RXD -- enable_uart=1 in boot config.txt, kernel owns this",
}

ALL_HEADER_GPIO = [g for g in range(0, 28) if g not in EXCLUDED]


def robot_service_active() -> bool:
    result = subprocess.run(
        ["systemctl", "--user", "is-active", "robot.service"],
        capture_output=True,
        text=True,
    )
    return result.stdout.strip() == "active"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--force",
        action="store_true",
        help="skip the robot.service-must-be-stopped check",
    )
    parser.add_argument(
        "--period",
        type=float,
        default=1.0,
        help="square-wave period in seconds (default 1.0 = 1 Hz)",
    )
    args = parser.parse_args()

    if not args.force and robot_service_active():
        print(
            "robot.service is active -- stop it first so it isn't holding "
            "any of these pins:\n"
            "  systemctl --user stop robot.service\n"
            "(re-run with --force to override)",
            file=sys.stderr,
        )
        return 1

    print("Excluded (not general-purpose GPIO, not toggled):")
    for gpio in sorted(EXCLUDED):
        print(f"  GPIO{gpio}: {EXCLUDED[gpio]}")
    print("Notes on the rest (informational only, all are still toggled):")
    for gpio in sorted(NOTES):
        print(f"  GPIO{gpio}: {NOTES[gpio]}")

    devices: dict[int, DigitalOutputDevice] = {}
    failed: dict[int, str] = {}
    for gpio in ALL_HEADER_GPIO:
        try:
            devices[gpio] = DigitalOutputDevice(gpio, initial_value=False)
        except Exception as exc:  # noqa: BLE001 -- report and keep going
            failed[gpio] = str(exc)

    if failed:
        print("\nFailed to claim as output (reported, not fatal):")
        for gpio, reason in failed.items():
            print(f"  GPIO{gpio}: {reason}")

    print(
        f"\nToggling {len(devices)} GPIO(s) at {1.0 / args.period:.2f} Hz: "
        f"{sorted(devices)}"
    )
    print("Ctrl+C to stop.\n")

    half_period = args.period / 2.0
    state = False
    try:
        while True:
            state = not state
            for device in devices.values():
                device.value = state
            print(f"\r{'HIGH' if state else 'LOW ':<4} @ {time.strftime('%H:%M:%S')}", end="", flush=True)
            time.sleep(half_period)
    except KeyboardInterrupt:
        print("\nStopping, driving all pins low...")
    finally:
        for device in devices.values():
            device.off()
            device.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
