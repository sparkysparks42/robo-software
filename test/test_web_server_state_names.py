# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""The web UI's main-state names (web/server.py::_state_name), shown when it explains why
the jog pads are disabled. The table used to be hand-written and stopped at SECURITY (7), so map,
explore and goto all showed "?" (2026-09-25); it is now derived from config's STATE_* constants."""

import unittest

import config
from web.server import _state_name


class StateNameTest(unittest.TestCase):
    def test_every_config_state_has_a_real_name(self):
        states = {k: v for k, v in vars(config).items() if k.startswith("STATE_") and isinstance(v, int)}
        self.assertGreaterEqual(len(states), 11)
        for const, value in states.items():
            self.assertEqual(_state_name(value), const[len("STATE_"):], const)

    def test_the_states_that_used_to_show_a_question_mark(self):
        self.assertEqual(_state_name(config.STATE_MAP_SPACE), "MAP_SPACE")
        self.assertEqual(_state_name(config.STATE_EXPLORE), "EXPLORE")
        self.assertEqual(_state_name(config.STATE_GOTO), "GOTO")

    def test_existing_names_are_unchanged(self):
        self.assertEqual(_state_name(0), "IDLE")
        self.assertEqual(_state_name(1), "WAITING_COMMAND")
        self.assertEqual(_state_name(2), "APRIL_TAG")
        self.assertEqual(_state_name(7), "SECURITY")

    def test_missing_or_unknown_state_is_a_question_mark(self):
        self.assertEqual(_state_name(None), "?")
        self.assertEqual(_state_name(999), "?")
        self.assertEqual(_state_name("not-a-state"), "?")


if __name__ == "__main__":
    unittest.main()
