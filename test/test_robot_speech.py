# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""TTS_ENGINE branch in robot_speech.speak() (added 2026-09-16, alongside Piper support). No
hardware, no real audio -- envoy.run/_speak_piper/subprocess.run are all patched out so running
these tests never actually speaks."""

import json
import sys
import unittest
from unittest.mock import MagicMock, patch

import config
import robot_speech


class TestSpeakEngineSelection(unittest.TestCase):
    def setUp(self):
        # speak() reads config.TTS_ENGINE fresh on every call (module attribute, not imported by
        # value), so patching the attribute here is enough -- no need to touch os.environ.
        patcher = patch.object(config, "TTS_ENGINE", config.TTS_ENGINE_ESPEAK)
        patcher.start()
        self.addCleanup(patcher.stop)
        interface = patch.object(config, "AUDIO_INTERFACE", config.AUDIO_INTERFACE_OPENWAKEWORD)
        interface.start()
        self.addCleanup(interface.stop)
        # Never let a stale loaded voice leak between tests.
        robot_speech._PIPER_VOICE = None

    def test_default_engine_uses_espeak(self):
        with patch("robot_speech.envoy.run") as mock_run, \
             patch("robot_speech._speak_piper") as mock_piper:
            robot_speech.speak("hello")
        mock_run.assert_called_once()
        self.assertIn("espeak", mock_run.call_args.args[0])
        mock_piper.assert_not_called()

    def test_piper_engine_bypasses_espeak(self):
        config.TTS_ENGINE = config.TTS_ENGINE_PIPER
        with patch("robot_speech.envoy.run") as mock_run, \
             patch("robot_speech._speak_piper") as mock_piper:
            robot_speech.speak("hello")
        mock_piper.assert_called_once_with("hello", None)
        mock_run.assert_not_called()

    def test_text_is_sanitized_before_either_engine(self):
        config.TTS_ENGINE = config.TTS_ENGINE_PIPER
        with patch("robot_speech._speak_piper") as mock_piper:
            robot_speech.speak('say "this" and `that` and $money')
        mock_piper.assert_called_once_with("say this and that and money", None)

    def test_gate_wraps_the_piper_path_too(self):
        config.TTS_ENGINE = config.TTS_ENGINE_PIPER
        gate = MagicMock()
        robot_speech.install_gate(gate)
        try:
            with patch("robot_speech._speak_piper"):
                robot_speech.speak("hello")
            gate.begin.assert_called_once()
            gate.end.assert_called_once()
        finally:
            robot_speech.install_gate(None)

    def test_piper_failure_is_caught_not_raised(self):
        config.TTS_ENGINE = config.TTS_ENGINE_PIPER
        with patch("robot_speech._speak_piper", side_effect=RuntimeError("boom")):
            robot_speech.speak("hello")  # must not raise


class TestSpeakPiper(unittest.TestCase):
    def setUp(self):
        robot_speech._PIPER_VOICE = None

    def test_synthesizes_and_pipes_wav_bytes_to_paplay_no_file(self):
        fake_voice = MagicMock()

        def fake_synthesize_wav(text, wf):
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(16000)
            wf.writeframes(b"\x00\x01" * 10)

        fake_voice.synthesize_wav.side_effect = fake_synthesize_wav

        with patch("robot_speech._get_piper_voice", return_value=fake_voice), \
             patch("robot_speech.subprocess.run") as mock_subprocess_run:
            robot_speech._speak_piper("hello")

        fake_voice.synthesize_wav.assert_called_once()
        self.assertEqual(fake_voice.synthesize_wav.call_args.args[0], "hello")
        mock_subprocess_run.assert_called_once()
        args, kwargs = mock_subprocess_run.call_args
        self.assertEqual(args[0], ["paplay", "--volume={}".format(round(65536 * config.PIPER_PLAYBACK_VOLUME))])
        self.assertIsInstance(kwargs["input"], bytes)
        self.assertGreater(len(kwargs["input"]), 0)

    def test_length_scale_is_passed_to_piper_as_a_synthesis_config(self):
        # goto's "I have a rived" is slowed 1.3x so the small voice lands its final d.
        fake_voice = MagicMock()

        def fake_synthesize_wav(text, wf, **kwargs):
            wf.setnchannels(1)
            wf.setsampwidth(2)
            wf.setframerate(16000)
            wf.writeframes(b"\x00\x01" * 10)

        fake_voice.synthesize_wav.side_effect = fake_synthesize_wav
        fake_piper = MagicMock()
        with patch.dict(sys.modules, {"piper": fake_piper}), \
             patch("robot_speech._get_piper_voice", return_value=fake_voice), \
             patch("robot_speech.subprocess.run"):
            robot_speech._speak_piper("hello", 1.3)

        fake_piper.SynthesisConfig.assert_called_once_with(length_scale=1.3)
        self.assertIs(
            fake_voice.synthesize_wav.call_args.kwargs["syn_config"], fake_piper.SynthesisConfig.return_value,
        )

    def test_speak_status_forwards_piper_length_scale(self):
        import robot_support
        with patch("robot_support.speak") as mock_speak:
            robot_support.speak_status('I have "a rived"', piper_length_scale=1.3)
        mock_speak.assert_called_once_with("I have a rived", piper_text=None, piper_length_scale=1.3)



class TestSpeakOpenAIMode(unittest.TestCase):
    """2026-10-14: in OpenAI mode every speak() line uses the Realtime agent's voice via the
    speech endpoint, falling back to the local engine on failure."""

    def setUp(self):
        for name, value in (
            ("AUDIO_INTERFACE", config.AUDIO_INTERFACE_OPENAI_REALTIME),
            ("TTS_ENGINE", config.TTS_ENGINE_PIPER),
        ):
            patcher = patch.object(config, name, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        robot_speech._OPENAI_TTS_CACHE.clear()

    def test_openai_voice_replaces_the_local_engine(self):
        with patch("robot_speech._speak_openai_tts", return_value=True) as openai_tts, \
             patch("robot_speech._speak_piper") as piper:
            robot_speech.speak("I have arrived", piper_text="I have a rived", piper_length_scale=1.3)
        openai_tts.assert_called_once_with("I have arrived")  # plain text, not the Piper respelling
        piper.assert_not_called()

    def test_openai_failure_falls_back_to_piper_with_its_respelling(self):
        with patch("robot_speech._openai_tts_pcm", side_effect=OSError("offline")), \
             patch("robot_speech._speak_piper") as piper:
            robot_speech.speak("I have arrived", piper_text="I have a rived", piper_length_scale=1.3)
        piper.assert_called_once_with("I have a rived", 1.3)

    def test_session_suppression_still_wins(self):
        flag = robot_speech.VoiceSessionFlag()
        flag.begin()
        robot_speech._VOICE_SESSION = flag
        try:
            with patch("robot_speech._speak_openai_tts") as openai_tts:
                robot_speech.speak("Localized")
            openai_tts.assert_not_called()
        finally:
            robot_speech._VOICE_SESSION = None

    def test_tts_request_uses_the_agent_voice_and_is_cached(self):
        fake_resp = MagicMock()
        fake_resp.__enter__.return_value.read.return_value = b"\x10\x00" * 4
        with patch.dict("os.environ", {"OPENAI_API_KEY": "test-key"}), \
             patch.object(config, "OPENAI_REALTIME_OUTPUT_GAIN", 1.0), \
             patch("urllib.request.urlopen", return_value=fake_resp) as urlopen:
            first = robot_speech._openai_tts_pcm("Localized")
            second = robot_speech._openai_tts_pcm("Localized")
        self.assertEqual(first, second)
        urlopen.assert_called_once()
        body = json.loads(urlopen.call_args.args[0].data)
        self.assertEqual(body["voice"], config.OPENAI_REALTIME_VOICE)
        self.assertEqual(body["input"], "Localized")
        self.assertEqual(body["response_format"], "pcm")

    def test_tts_applies_the_realtime_gain(self):
        fake_resp = MagicMock()
        fake_resp.__enter__.return_value.read.return_value = (1000).to_bytes(2, "little", signed=True)
        with patch.dict("os.environ", {"OPENAI_API_KEY": "test-key"}), \
             patch.object(config, "OPENAI_REALTIME_OUTPUT_GAIN", 1.4), \
             patch("urllib.request.urlopen", return_value=fake_resp):
            pcm = robot_speech._openai_tts_pcm("Battery low")
        self.assertEqual(int.from_bytes(pcm, "little", signed=True), 1400)

    def test_missing_api_key_falls_back(self):
        with patch.dict("os.environ", {"OPENAI_API_KEY": ""}), \
             patch("robot_speech._speak_piper") as piper:
            robot_speech.speak("Localized")
        piper.assert_called_once_with("Localized", None)



class TestPlayClip(unittest.TestCase):
    """2026-10-15: halloween's scary line is a pre-rendered clip played through play_clip()."""

    def test_existing_clip_plays_with_wake_word_muted(self):
        gate = MagicMock()
        with patch.object(robot_speech, "_GATE", gate), \
             patch("robot_speech.os.path.isfile", return_value=True), \
             patch("robot_speech.subprocess.run", return_value=MagicMock(returncode=0)) as run, \
             patch("robot_speech.speak") as speak:
            robot_speech.play_clip("sounds/clip.wav", fallback_text="Boo")
        self.assertEqual(run.call_args.args[0], ["paplay", "sounds/clip.wav"])
        gate.begin.assert_called_once()
        gate.end.assert_called_once()
        speak.assert_not_called()

    def test_missing_clip_falls_back_to_speech(self):
        with patch("robot_speech.os.path.isfile", return_value=False), \
             patch("robot_speech.subprocess.run") as run, \
             patch("robot_speech.speak") as speak:
            robot_speech.play_clip("sounds/missing.wav", fallback_text="Boo")
        run.assert_not_called()
        speak.assert_called_once_with("Boo")

    def test_paplay_failure_falls_back_to_speech(self):
        with patch("robot_speech.os.path.isfile", return_value=True), \
             patch("robot_speech.subprocess.run", return_value=MagicMock(returncode=1)), \
             patch("robot_speech.speak") as speak:
            robot_speech.play_clip("sounds/clip.wav", fallback_text="Boo")
        speak.assert_called_once_with("Boo")

    def test_realtime_session_suppresses_the_clip(self):
        flag = robot_speech.VoiceSessionFlag()
        flag.begin()
        with patch.object(robot_speech, "_VOICE_SESSION", flag), \
             patch("robot_speech.subprocess.run") as run, \
             patch("robot_speech.speak") as speak:
            robot_speech.play_clip("sounds/clip.wav", fallback_text="Boo")
        run.assert_not_called()
        speak.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)
