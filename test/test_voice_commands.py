# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest

from config import (
    OWW_COMMAND_ROBO,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_APRIL,
    OWW_COMMAND_LINE,
    OWW_COMMAND_GOTO,
    OWW_COMMAND_SCAN,
    OWW_COMMAND_STOP,
    OWW_COMMAND_FACE,
    STATE_WAITING_COMMAND,
    STATE_IDLE,
    STATE_APRIL_TAG,
    STATE_FOLLOW_LINE,
    STATE_SCAN_SPACE,
    STATE_FOLLOW_FACE,
)


def map_prediction_to_command(pred):
    result = 0
    if pred.get("rowbow", 0) >= 0.75:
        result = OWW_COMMAND_ROBO
    if pred.get("Sleep", 0) >= 0.50:
        result = OWW_COMMAND_SLEEP
    if pred.get("Find_April_Tag", 0) >= 0.50:
        result = OWW_COMMAND_APRIL
    if pred.get("Follow_Line", 0) >= 0.50:
        result = OWW_COMMAND_LINE
    if pred.get("stop", 0) >= 0.20:
        result = OWW_COMMAND_STOP
    if pred.get("Scan", 0) >= 0.50:
        result = OWW_COMMAND_SCAN
    if pred.get("Go_To", 0) >= 0.50:
        result = OWW_COMMAND_GOTO
    if pred.get("one", 0) >= 0.50:
        result = OWW_COMMAND_FACE
    return result


def waiting_command_transition(command, current_state=STATE_WAITING_COMMAND):
    if command == OWW_COMMAND_APRIL:
        return STATE_APRIL_TAG
    if command == OWW_COMMAND_LINE:
        return STATE_FOLLOW_LINE
    if command == OWW_COMMAND_FACE:
        return STATE_FOLLOW_FACE
    if command in (OWW_COMMAND_SLEEP, OWW_COMMAND_STOP):
        return STATE_IDLE
    if command == OWW_COMMAND_SCAN:
        return STATE_SCAN_SPACE
    return current_state


class TestVoiceCommandRecognition(unittest.TestCase):
    def test_rowbow(self):
        self.assertEqual(map_prediction_to_command({"rowbow": 0.9}), OWW_COMMAND_ROBO)

    def test_sleep(self):
        self.assertEqual(map_prediction_to_command({"Sleep": 0.9}), OWW_COMMAND_SLEEP)

    def test_april(self):
        self.assertEqual(map_prediction_to_command({"Find_April_Tag": 0.9}), OWW_COMMAND_APRIL)

    def test_line(self):
        self.assertEqual(map_prediction_to_command({"Follow_Line": 0.9}), OWW_COMMAND_LINE)

    def test_stop(self):
        self.assertEqual(map_prediction_to_command({"stop": 0.5}), OWW_COMMAND_STOP)

    def test_scan(self):
        self.assertEqual(map_prediction_to_command({"Scan": 0.9}), OWW_COMMAND_SCAN)

    def test_goto(self):
        self.assertEqual(map_prediction_to_command({"Go_To": 0.9}), OWW_COMMAND_GOTO)

    def test_one_maps_face(self):
        self.assertEqual(map_prediction_to_command({"one": 0.9}), OWW_COMMAND_FACE)

    def test_unused_models_have_no_effect(self):
        for mdl in ("hey_jarvis", "two", "three", "four"):
            self.assertEqual(map_prediction_to_command({mdl: 0.99}), 0)


class TestWaitingCommandStateTransitions(unittest.TestCase):
    def test_april_state(self):
        self.assertEqual(waiting_command_transition(OWW_COMMAND_APRIL), STATE_APRIL_TAG)

    def test_line_state(self):
        self.assertEqual(waiting_command_transition(OWW_COMMAND_LINE), STATE_FOLLOW_LINE)

    def test_face_state(self):
        self.assertEqual(waiting_command_transition(OWW_COMMAND_FACE), STATE_FOLLOW_FACE)

    def test_sleep_state(self):
        self.assertEqual(waiting_command_transition(OWW_COMMAND_SLEEP), STATE_IDLE)

    def test_stop_state(self):
        self.assertEqual(waiting_command_transition(OWW_COMMAND_STOP), STATE_IDLE)

    def test_scan_state(self):
        self.assertEqual(waiting_command_transition(OWW_COMMAND_SCAN), STATE_SCAN_SPACE)

    def test_unknown_stays_waiting(self):
        self.assertEqual(waiting_command_transition(999), STATE_WAITING_COMMAND)


class TestVoiceCommandCatalog(unittest.TestCase):
    def test_spoken_commands_match_loaded_models(self):
        from voice_command_catalog import VOICE_COMMAND_SPEECH, VOICE_WAKEWORD_MODELS

        expected = tuple(model.replace("_", " " ).lower() for model in VOICE_WAKEWORD_MODELS)
        self.assertEqual(VOICE_COMMAND_SPEECH, expected)

    def test_list_commands_is_not_a_voice_wakeword(self):
        from voice_command_catalog import VOICE_WAKEWORD_MODELS

        self.assertNotIn("List_Commands", VOICE_WAKEWORD_MODELS)

if __name__ == "__main__":
    unittest.main(verbosity=2)
