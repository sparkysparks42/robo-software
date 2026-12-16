# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from __future__ import annotations

import navigation
from config import STATE_IDLE
from robot_logging import get_logger
from robot_support import speak_status

logger = get_logger("behaviors/map_space")


def run_map_mode() -> int:
    """`robo map` stub. Documentation/TODO.md's map/explore consolidation (2026-09-18) retired this mode's old
    random-bounce roam loop (since removed everywhere: every roaming behavior patrols the map with
    behaviors/scan.py) and folded its one genuinely
    unique behavior -- bootstrapping a brand-new, nothing-to-localize-against-yet map -- into
    `robo explore` itself (see `behaviors/explore.py`'s `explore_state["fresh"]` branch). `robo
    map` now has nothing left to do, and is reserved for a real wall-follow implementation instead
    (Documentation/TODO.md, "Wall-follow behavior for `robo map`") -- undesigned as of this stub; see that
    section's open questions before building it.
    """
    logger.warning("map: not implemented yet -- try explore instead")
    speak_status("Wall following isn't built yet. Try explore instead.")
    navigation.allStop()
    return STATE_IDLE
