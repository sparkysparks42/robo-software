#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""
Per-motor direction check.

Pulses ONE motor at a time in ONE direction at 100% PWM, so you can see exactly
which motor/direction drives strongly, weakly, or not at all. Best observed with
the robot LIFTED (wheels off the ground) so each wheel spins freely.

Run with robot.service STOPPED.

Usage:
    cd ~/robot/src/robosrc
    ~/robot/robotenv/bin/python tools/motor_check.py
    ~/robot/robotenv/bin/python tools/motor_check.py --pulse 1.5 --gap 3
"""

import argparse
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))

from drivers.motor_driver import build_motor_driver

STEPS = {
    "left-fwd": ("LEFT wheel FORWARD", 1.0, 0.0),
    "left-rev": ("LEFT wheel REVERSE", -1.0, 0.0),
    "right-fwd": ("RIGHT wheel FORWARD", 0.0, 1.0),
    "right-rev": ("RIGHT wheel REVERSE", 0.0, -1.0),
    "both-fwd": ("BOTH FORWARD", 1.0, 1.0),
    "both-rev": ("BOTH REVERSE", -1.0, -1.0),
}


def run_one(motor, label, l, r, pulse, pwm, countdown=5):
    print(f"\n*** About to run: {label}  (PWM {pwm}, {pulse}s) ***")
    print("    Watch that wheel. Starting in:")
    for i in range(countdown, 0, -1):
        print(f"      {i}...", flush=True)
        time.sleep(1.0)
    print(f"  >>> RUNNING: {label}", flush=True)
    motor.drive(l * pwm, r * pwm)
    time.sleep(pulse)
    motor.stop()
    print("  stopped.", flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--pulse", type=float, default=1.5, help="Seconds to run each motor.")
    p.add_argument("--gap", type=float, default=3.0, help="Seconds between steps to observe.")
    p.add_argument("--pwm", type=float, default=1.0, help="PWM 0-1.")
    p.add_argument("--only", choices=list(STEPS.keys()), help="Run just ONE move and exit.")
    args = p.parse_args()

    if args.only:
        motor = build_motor_driver()
        try:
            label, l, r = STEPS[args.only]
            run_one(motor, label, l, r, args.pulse, args.pwm, countdown=6)
            print("\nDone. Did that wheel spin? strong / weak / nothing? right direction?")
        finally:
            motor.stop()
        return

    s = float(args.pwm)
    # (label, left_speed, right_speed)
    seq = [
        ("LEFT  wheel  FORWARD", s, 0.0),
        ("LEFT  wheel  REVERSE", -s, 0.0),
        ("RIGHT wheel  FORWARD", 0.0, s),
        ("RIGHT wheel  REVERSE", 0.0, -s),
        ("BOTH         FORWARD", s, s),
        ("BOTH         REVERSE", -s, -s),
    ]

    print("=== Per-motor direction check ===")
    print(f"pulse={args.pulse}s  pwm={s}")
    print("LIFT THE ROBOT so the wheels spin freely, then watch each wheel.")
    print("Starting in 5s...")
    time.sleep(5)

    motor = build_motor_driver()
    try:
        for label, l, r in seq:
            print(f"\nNEXT: {label}  (in {args.gap:.0f}s)", flush=True)
            time.sleep(args.gap)
            print(f"  >>> RUNNING: {label}", flush=True)
            motor.drive(l, r)
            time.sleep(args.pulse)
            motor.stop()
            print("  stopped.", flush=True)
        print("\nDone. Tell me for EACH: did the wheel spin, and how strongly "
              "(strong / weak / not at all), and in the right direction?")
    finally:
        motor.stop()


if __name__ == "__main__":
    main()
