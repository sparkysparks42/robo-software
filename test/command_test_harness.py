#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from config import (
    OWW_COMMAND_APRIL,
    OWW_COMMAND_FACE,
    OWW_COMMAND_LINE,
    OWW_COMMAND_LIST_COMMANDS,
    OWW_COMMAND_RELOCALIZE,
    OWW_COMMAND_SCAN,
    OWW_COMMAND_SECURITY,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_STOP,
    STATE_APRIL_TAG,
    STATE_FOLLOW_FACE,
    STATE_FOLLOW_LINE,
    STATE_IDLE,
    STATE_SCAN_SPACE,
    STATE_SECURITY,
    STATE_WAITING_COMMAND,
)


@dataclass
class Outcome:
    next_state: int
    message: str | None


UTILITY_WAITING_MESSAGES = {
    OWW_COMMAND_LIST_COMMANDS: "Speak command list",
    OWW_COMMAND_RELOCALIZE: "Run relocalize",
}


def waiting_command_transition(command: int, current_state: int = STATE_WAITING_COMMAND) -> Outcome:
    if command == OWW_COMMAND_APRIL:
        return Outcome(STATE_APRIL_TAG, "Finding April Tag")
    if command == OWW_COMMAND_LINE:
        return Outcome(STATE_FOLLOW_LINE, "Follow Line")
    if command == OWW_COMMAND_FACE:
        return Outcome(STATE_FOLLOW_FACE, "Follow Face")
    if command in (OWW_COMMAND_SLEEP, OWW_COMMAND_STOP):
        return Outcome(STATE_IDLE, "Going To Sleep")
    if command == OWW_COMMAND_SCAN:
        return Outcome(STATE_SCAN_SPACE, "Scanning")
    if command == OWW_COMMAND_SECURITY:
        return Outcome(STATE_SECURITY, "Security mode")
    if command in UTILITY_WAITING_MESSAGES:
        return Outcome(current_state, UTILITY_WAITING_MESSAGES[command])
    return Outcome(current_state, None)


def run() -> int:
    tests = [
        ("APRIL", OWW_COMMAND_APRIL, STATE_APRIL_TAG, "Finding April Tag"),
        ("LINE", OWW_COMMAND_LINE, STATE_FOLLOW_LINE, "Follow Line"),
        ("FACE", OWW_COMMAND_FACE, STATE_FOLLOW_FACE, "Follow Face"),
        ("SLEEP", OWW_COMMAND_SLEEP, STATE_IDLE, "Going To Sleep"),
        ("STOP", OWW_COMMAND_STOP, STATE_IDLE, "Going To Sleep"),
        ("SCAN", OWW_COMMAND_SCAN, STATE_SCAN_SPACE, "Scanning"),
        ("SECURITY", OWW_COMMAND_SECURITY, STATE_SECURITY, "Security mode"),
        ("LIST_COMMANDS", OWW_COMMAND_LIST_COMMANDS, STATE_WAITING_COMMAND, "Speak command list"),
        ("RELOCALIZE", OWW_COMMAND_RELOCALIZE, STATE_WAITING_COMMAND, "Run relocalize"),
        ("UNKNOWN", 999, STATE_WAITING_COMMAND, None),
    ]

    failed = 0
    for name, cmd, expected_state, expected_message in tests:
        out = waiting_command_transition(cmd)
        ok = out.next_state == expected_state and out.message == expected_message
        print(
            "TEST {}: next_state={} expected={} message={!r} expected_message={!r} -> {}".format(
                name,
                out.next_state,
                expected_state,
                out.message,
                expected_message,
                "PASS" if ok else "FAIL",
            )
        )
        if not ok:
            failed += 1

    print("\nSUMMARY: {}/{} passed".format(len(tests) - failed, len(tests)))
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(run())
