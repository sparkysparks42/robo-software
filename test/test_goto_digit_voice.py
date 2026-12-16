# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest
from unittest.mock import patch

import audio_pipeline
from config import GOTO_DIGIT_WINDOW_SEC, OWW_COMMAND_GOTO, OWW_COMMAND_STOP
from voice_command_catalog import VOICE_GOTO_DIGIT_WORDS, VOICE_WAKEWORD_MODELS


def _zero_prediction(**overrides):
    pred = {name: 0.0 for name in VOICE_WAKEWORD_MODELS}
    pred.update(overrides)
    return pred


class FakeMic:
    def read(self, chunk, exception_on_overflow=True):
        return bytes(chunk * 2)  # int16 silence


class FakeOwwModel:
    def __init__(self, prediction):
        self.prediction = prediction
        self.reset_calls = 0

    def predict(self, _buf):
        return self.prediction

    def reset(self):
        self.reset_calls += 1


def _check(prediction, digit_wait_state, now):
    with patch("audio_pipeline.monotonic", return_value=now):
        return audio_pipeline.CheckForAudioCommand(
            FakeMic(), FakeOwwModel(prediction), digit_wait_state=digit_wait_state
        )


class TestListeningOff(unittest.TestCase):
    def test_listening_off_scores_nothing_and_resets_on_resume(self):
        from robot_speech import ListeningFlag

        listening = ListeningFlag()
        listening.set(False)
        model = FakeOwwModel({name: 1.0 for name in VOICE_WAKEWORD_MODELS})
        muted = {"was_muted": False}
        result = audio_pipeline.CheckForAudioCommand(FakeMic(), model, muted_state=muted, listening=listening)
        self.assertEqual(result, 0)
        self.assertTrue(muted["was_muted"])
        self.assertEqual(model.reset_calls, 0)
        listening.set(True)
        result = audio_pipeline.CheckForAudioCommand(FakeMic(), model, muted_state=muted, listening=listening)
        self.assertEqual(result, 0)  # first chunk back only resets the model
        self.assertEqual(model.reset_calls, 1)


class TestGotoDigitStateMachine(unittest.TestCase):
    def test_stop_wins_over_every_simultaneous_model(self):
        for deadline in (None, 99.0, 102.0):
            with self.subTest(deadline=deadline):
                state = {"deadline": deadline}
                model = FakeOwwModel({name: 1.0 for name in VOICE_WAKEWORD_MODELS})
                with patch("audio_pipeline.monotonic", return_value=100.0):
                    result = audio_pipeline.CheckForAudioCommand(FakeMic(), model, digit_wait_state=state)
                self.assertEqual(result, OWW_COMMAND_STOP)
                self.assertIsNone(state["deadline"])
                self.assertEqual(model.reset_calls, 1)

    def test_stop_cancels_digit_window_across_chunks(self):
        state = {"deadline": 102.0}
        self.assertEqual(_check(_zero_prediction(stop=0.20), state, now=100.0), OWW_COMMAND_STOP)
        self.assertEqual(_check(_zero_prediction(two=0.9), state, now=100.1), 0)

    def test_stop_without_digit_state_wins_over_scan(self):
        result = audio_pipeline.CheckForAudioCommand(
            FakeMic(), FakeOwwModel(_zero_prediction(stop=0.9, Scan=0.9))
        )
        self.assertEqual(result, OWW_COMMAND_STOP)

    def test_go_to_alone_awaits_instead_of_dispatching(self):
        state = {"deadline": None}
        result = _check(_zero_prediction(Go_To=0.9), state, now=100.0)
        self.assertEqual(result, 0)
        self.assertEqual(state["deadline"], 100.0 + GOTO_DIGIT_WINDOW_SEC)

    def test_digit_within_window_dispatches_tagged_goto(self):
        state = {"deadline": 100.0 + GOTO_DIGIT_WINDOW_SEC}
        result = _check(_zero_prediction(two=0.9), state, now=100.5)
        self.assertEqual(result, (OWW_COMMAND_GOTO, (2,)))
        self.assertIsNone(state["deadline"])

    def test_all_digit_words_map_to_their_tag_id(self):
        for word, tag_id in VOICE_GOTO_DIGIT_WORDS.items():
            state = {"deadline": 100.0 + GOTO_DIGIT_WINDOW_SEC}
            result = _check(_zero_prediction(**{word: 0.9}), state, now=100.1)
            self.assertEqual(result, (OWW_COMMAND_GOTO, (tag_id,)), msg=word)

    def test_timeout_without_digit_falls_back_to_bare_goto(self):
        state = {"deadline": 100.0}
        result = _check(_zero_prediction(), state, now=100.0 + GOTO_DIGIT_WINDOW_SEC + 0.1)
        self.assertEqual(result, OWW_COMMAND_GOTO)
        self.assertIsNone(state["deadline"])

    def test_digit_heard_without_a_pending_goto_is_log_only(self):
        state = {"deadline": None}
        result = _check(_zero_prediction(three=0.9), state, now=100.0)
        self.assertEqual(result, 0)

    def test_digit_heard_after_window_already_expired_is_log_only(self):
        # Same chunk as the timeout: the bare-GOTO fallback wins, matching audio_pipeline's
        # last-write-wins ordering (timeout check runs before the digit loop).
        state = {"deadline": 100.0}
        result = _check(_zero_prediction(four=0.9), state, now=100.0 + GOTO_DIGIT_WINDOW_SEC + 0.1)
        self.assertEqual(result, OWW_COMMAND_GOTO)

    def test_go_to_without_state_tracking_dispatches_immediately(self):
        # No digit_wait_state supplied (e.g. a caller that doesn't track cross-call state) --
        # matches the pre-goto-digit-machine behavior rather than silently dropping "go to".
        with patch("audio_pipeline.monotonic", return_value=100.0):
            result = audio_pipeline.CheckForAudioCommand(
                FakeMic(), FakeOwwModel(_zero_prediction(Go_To=0.9))
            )
        self.assertEqual(result, OWW_COMMAND_GOTO)


if __name__ == "__main__":
    unittest.main(verbosity=2)
