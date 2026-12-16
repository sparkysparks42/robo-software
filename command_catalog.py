# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Live introspection of what commands the FIFO command path accepts, for the OpenAI voice agent.

WHY THIS EXISTS
----------------
The operator's explicit requirement: the voice agent must not hardcode which robo commands exist.
As commands get added to the existing pipeline (config.py -> test_injector.py -> robotmain.py ->
robo), the voice layer must pick them up automatically, with zero changes here. So this module does
not describe commands itself -- it reads the two places that already do, at call time:

1. `robo`'s own usage() heredoc -- the existing human-readable description of every command and its
   argument shape (e.g. "robo spin <degrees> [speed]").
2. `test_injector.COMMAND_NAME_MAP` -- the live table of every bare (no-argument) FIFO token,
   imported directly rather than copied, so a new entry there shows up here with no edit to this
   file.

Dependency-light on purpose (no alsaaudio/openai/websockets imports) so it's usable from the voice
process, a REPL, or a future test with no audio hardware in the loop.
"""

from __future__ import annotations

import re
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent
_USAGE_START_RE = re.compile(r"cat\s*<<'USAGE'\s*$")
_USAGE_END_RE = re.compile(r"^USAGE\s*$")


def get_cli_usage_text(repo_root: Path | None = None) -> str:
    """Return `robo`'s own usage() heredoc, verbatim, read straight off the CLI script.

    This IS the argument-shape documentation (spin/drive/arc/goto/mark-tag/jog/cam signatures, plus
    every plain subcommand) -- reading it out of `robo` rather than re-describing it here is what
    keeps this catalog honest without a second, hand-maintained copy.
    """
    root = repo_root or REPO_ROOT
    lines = (root / "robo").read_text().splitlines()
    body: list[str] = []
    in_usage = False
    for line in lines:
        if not in_usage:
            if _USAGE_START_RE.search(line):
                in_usage = True
            continue
        if _USAGE_END_RE.match(line):
            break
        body.append(line)
    if not body:
        raise RuntimeError("could not find the usage() heredoc inside 'robo' -- has it moved?")
    return "\n".join(body)


def get_known_bare_tokens() -> list[str]:
    """Sorted keys of test_injector.COMMAND_NAME_MAP, imported live -- not copied. A new bare
    command added there shows up here automatically, with no change to this file."""
    from test_injector import COMMAND_NAME_MAP

    return sorted(COMMAND_NAME_MAP.keys())


# How a human-facing `robo <subcommand> [args]` line in the usage text maps to the raw uppercase
# FIFO token the run_command tool actually writes. This is a fixed TRANSLATION RULE (derived from
# how test_injector.py's parsers already work), not a per-command list -- it holds for every
# command, including ones added after this file was written.
_TOKEN_TRANSLATION_NOTE = """
How to turn a "robo ..." line above into the token run_command actually sends:
  - Take the subcommand name, upper-case it, replace hyphens/spaces with underscores.
    Example: "find-april-tag" -> "FIND_APRIL_TAG", "imu reset" -> "IMU_RESET".
  - If the usage line shows arguments (e.g. "<degrees>", "<tag_id>"), append them to the token
    as literal values separated by spaces, in the same order.
    Example: "robo spin -90 0.5" -> token "SPIN -90 0.5"; "robo goto 0" -> token "GOTO 0";
    "robo mark-tag 3" -> token "MARK_TAG 3"; "robo jog cw" -> token "JOG CW".
  - "wakeup" is a special case: its token is "WAKEUP". Commands split into three groups:
    (1) idle-only (jog/cam) -- only work while nothing else is running;
    (2) unconditional/primitive (stop/escape/spin/drive/arc/mark-tag/imu reset/imu recal/test-*)
        -- run regardless of state, but ALSO RETURN THE ROBOT TO IDLE once they finish, even if
        you were in the "waiting for a command" state right before running one;
    (3) everything else (scan/map/explore/goto/find-april-tag/follow-line/follow-face/follow-me/
        come-here/security/halloween/dance/list/relocalize) -- these ONLY dispatch while the robot is in
        its "waiting for a command" state, which ONLY "wakeup" enters (a successful group-2 command
        does NOT keep you in it -- it resets you back to idle).
    Rule of thumb: send "WAKEUP" immediately before every group-3 command, every single time --
    never assume an earlier wakeup still applies, especially right after running a group-2
    (primitive) command in the same conversation.
  - Read-only status/sensor subcommands are NOT FIFO tokens and run_command will reject them:
    "get-status" -> use the get_status tool; to see through the camera -> use the look tool. (Aiming
    the camera is a normal command: "cam ..." lines above become "CAM ..." tokens.)
  - If run_command rejects a token, it returns the reason. Read the reason, adjust, and retry --
    do not guess a second time without reading the rejection.
"""


def build_catalog_text() -> str:
    """What the list_commands tool returns to the model: the live usage text, the token-translation
    rule, and the derived bare-token list as a cross-check."""
    usage = get_cli_usage_text()
    tokens = ", ".join(get_known_bare_tokens())
    return (
        "Current robo commands (read live from the robot's own CLI help):\n\n"
        f"{usage}\n"
        f"{_TOKEN_TRANSLATION_NOTE}\n"
        f"Known bare (no-argument) tokens right now: {tokens}\n"
    )
