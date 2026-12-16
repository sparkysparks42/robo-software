# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import os
import sys
from pathlib import Path

# Unit tests must only run in GitHub Actions (.github/workflows/static-analysis.yml on a
# hardware-free ubuntu-latest runner) -- never on a robot itself, even with robot.service stopped.
# AGENTS.md has stated this since the 2026-09-12 migration off the old robot1-at-commit-time gate,
# but nothing enforced it: on 2026-09-15 the full suite was run directly on robot1 (twice) and
# robot2 (once) via SSH, once while robot.service was concurrently live, and the robot audibly spoke
# on its own during the run -- a real, physical side effect of tests + a running service sharing
# a machine, not merely a policy nicety. This import-time check makes that mistake structurally
# impossible to repeat by accident: `robot.service`'s presence at
# ~/.config/systemd/user/robot.service is what actually identifies "this machine is a robot" (every
# fleet member has it; no CI runner or plain dev-box clone ever does), independent of whether the
# service happens to be active right now.
#
# Deliberate, rare exception: set ALLOW_TESTS_ON_ROBOT=1 to bypass this for genuine
# hardware-in-the-loop test development, with robot.service stopped first
# (`systemctl --user stop robot.service`) per AGENTS.md's existing "never run ad-hoc test processes
# in parallel with robot.service" rule -- this variable being unset is what protects against the
# accidental case; only set it if you mean it.
if not os.environ.get("GITHUB_ACTIONS") and not os.environ.get("ALLOW_TESTS_ON_ROBOT"):
    _robot_unit = Path.home() / ".config" / "systemd" / "user" / "robot.service"
    if _robot_unit.exists():
        # A plain sys.exit()/raise here is NOT enough: confirmed on real hardware (2026-09-15) that
        # `python -m unittest discover` catches the exception raised while importing this package,
        # logs it as a single failed import, and then happily proceeds to import and run every
        # other test_*.py file directly anyway -- the exact opposite of what this guard exists for.
        # os._exit() is a hard process kill with no Python-catchable exception at all, so discover
        # has no chance to swallow it and move on.
        sys.stderr.write(
            "\nRefusing to run the unit test suite: this machine has "
            f"{_robot_unit} -- it's a robot, not a CI runner.\n"
            "Unit tests run in GitHub Actions only (.github/workflows/static-analysis.yml), "
            "per AGENTS.md's \"Static analysis & unit tests\" section. Running them here risks "
            "real hardware/audio side effects if robot.service is (or becomes) active.\n"
            "Push instead and check the GitHub Actions run, or use "
            "`py_compile` for a fast local syntax check.\n"
            "If you genuinely need to run tests here (hardware-in-the-loop development, "
            "robot.service stopped first), set ALLOW_TESTS_ON_ROBOT=1 explicitly.\n"
        )
        sys.stderr.flush()
        os._exit(1)
