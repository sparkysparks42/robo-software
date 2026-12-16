# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Everything the robot says, and the gate that stops it hearing itself.

WHY THIS EXISTS
---------------
The robot has a speaker and a microphone in the same room, and the microphone is running wake-word
recognition. On 2026-08-03 that closed the loop: `./robo list` speaks the voice-command menu aloud,
openwakeword heard the robot say its own wake words, and the robot executed them --

    fifo enqueue token=LIST_COMMANDS      <- robot starts speaking the menu
    prediction = 0.6684  -> push audio result into queue 3
    prediction = 0.5964  -> push audio result into queue 7
    prediction = 0.6740  -> state transition 1 -> 2      (WAITING_COMMAND -> APRIL_TAG)

-- putting itself into a roaming behavior, unprompted, at scores nowhere near the 0.50 thresholds.
With corner escape armed that is a safety problem, not a curiosity: an unprompted roam can trigger
an escape, and escape has no displacement bound.

`robo list` is merely the loudest case. Behaviors announce status routinely ("Alert intruder!",
"I am stuck", "Going To Sleep"), so any of them is a candidate.

HOW THE GATE WORKS, AND WHY IT IS A DEADLINE RATHER THAN A FLAG
--------------------------------------------------------------
The listener now runs in its OWN PROCESS, so a module-level boolean cannot reach it. The shared
state is a single `multiprocessing.Value('d')` holding a **monotonic deadline**: "ignore audio until
this timestamp". Linux `time.monotonic()` is CLOCK_MONOTONIC and therefore comparable across
processes, which is what makes a bare double sufficient.

A deadline beats a set/clear flag for two reasons:

1. **It cannot get stuck on.** If the speaking process dies mid-utterance, the deadline simply
   expires and hearing returns. A flag left set would deafen the robot permanently, which is a worse
   failure than the one this fixes.
2. **No clear-side race.** There is no window where the child samples the flag between "espeak
   finished" and "flag cleared".

The tail matters as much as the mute. espeak returning does not mean the sound has stopped reaching
the microphone -- there is speaker decay and, more importantly, PyAudio buffering, so the last chunk
of the robot's own voice is still queued. The listener also resets the model on resume, because
openwakeword accumulates context across chunks and would otherwise score the tail of the utterance
it just heard.

A SECOND, RELATED PROBLEM FOUND LIVE-TESTING THE OPENAI REALTIME INTERFACE (2026-09-11)
-----------------------------------------------------------------------------------------
`AUDIO_INTERFACE = OPENAI_REALTIME` has its own voice (the model's TTS) as the robot's mouth for
the duration of a session -- but robotmain's state machine still fires `speak()` on its own
schedule regardless (the WAKEUP acknowledgment "Yes how Can I help You", and "Going To Sleep" when
`STATE_WAITING_COMMAND`'s ~4-SECOND `wait` countdown -- far shorter than a real conversation --
expires). Both were heard live, audibly interrupting an open Realtime session. Root cause is
NOT openwakeword (it isn't even listening during an active session -- the mic is dedicated to the
session's own audio stream) -- it's `speak()` itself having no idea a Realtime session is using the
speaker right now. `VoiceSessionFlag` below is the fix: a second shared flag, set for the duration
of one Realtime session, that `speak()` checks and no-ops against. `robotmain.py`'s
`STATE_WAITING_COMMAND` timeout also checks it directly, so the wait countdown holds instead of
expiring mid-conversation -- otherwise a mode command (`explore`, `goto`, ...) the model sends after
a longer exchange would get silently dropped because `mainState` had already reverted to idle.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
from time import monotonic
from typing import Optional

import envoy

import config
from robot_logging import get_logger

logger = get_logger("robot_speech")

# The PipeWire sink every TTS path ultimately plays through -- see config.py's
# AUDIO_OUTPUT_DEVICE_NAME comment: espeak, Piper (paplay) and OpenAI Realtime's alsaaudio stream
# all follow the DEFAULT sink unless AUDIO_OUTPUT_DEVICE_NAME pins one path to a literal ALSA
# device. "@DEFAULT_AUDIO_SINK@" is wpctl's own alias for whichever sink that currently is, so this
# does not need to track a hardware-specific sink id/name itself.
_VOLUME_SINK = "@DEFAULT_AUDIO_SINK@"
_WPCTL_TIMEOUT_SEC = 5
_WPCTL_VOLUME_RE = re.compile(r"([\d.]+)")


def set_volume(percent: int) -> bool:
    """Set the default audio sink's output level to `percent` (0-100), clamped.

    This is the sink/hardware-mixer knob config.py's SPEECH_AMPLITUDE comment already points to as
    where loudness belongs: SPEECH_AMPLITUDE only scales espeak's own digital signal (and does
    nothing for Piper -- see config.py's PIPER_MODEL_PATH comment -- or for the OpenAI Realtime
    path, which has no volume knob of its own at all beyond OPENAI_REALTIME_OUTPUT_GAIN). The sink
    is the one stage all three actually share, so a single "speech volume" control has to live
    here rather than beside SPEECH_AMPLITUDE.
    """
    clamped = max(0, min(100, int(round(percent))))
    try:
        result = subprocess.run(
            ["wpctl", "set-volume", _VOLUME_SINK, "{:.2f}".format(clamped / 100.0)],
            capture_output=True,
            timeout=_WPCTL_TIMEOUT_SEC,
        )
    except Exception:
        logger.warning("set_volume(%s) failed to run wpctl", percent, exc_info=True)
        return False
    if result.returncode != 0:
        logger.warning(
            "set_volume(%s) wpctl exited %s: %s", percent, result.returncode, result.stderr
        )
        return False
    return True


def get_volume() -> Optional[int]:
    """Current default-sink volume as an integer percent, or None if it can't be read."""
    try:
        result = subprocess.run(
            ["wpctl", "get-volume", _VOLUME_SINK],
            capture_output=True,
            text=True,
            timeout=_WPCTL_TIMEOUT_SEC,
        )
    except Exception:
        logger.warning("get_volume() failed to run wpctl", exc_info=True)
        return None
    if result.returncode != 0:
        return None
    match = _WPCTL_VOLUME_RE.search(result.stdout)
    if not match:
        return None
    return max(0, min(100, round(float(match.group(1)) * 100)))

# Bounded so a crash between begin() and end() cannot deafen the robot forever. Nothing the robot
# says is anywhere near this long; it is a backstop, not a budget.
MAX_UTTERANCE_SEC = 30.0

# Covers speaker decay plus PyAudio's input buffer still holding the robot's own voice.
SPEECH_TAIL_SEC = 1.0


class SpeechGate:
    """Shared 'do not listen' deadline. Safe to use with or without a shared value."""

    def __init__(self, shared=None, tail_sec: float = SPEECH_TAIL_SEC):
        self._shared = shared
        self._tail_sec = float(tail_sec)
        self._local_until = 0.0

    def _set_until(self, ts: float) -> None:
        if self._shared is not None:
            with self._shared.get_lock():
                # Never pull the deadline in: overlapping utterances must extend, not truncate.
                if ts > self._shared.value:
                    self._shared.value = ts
        else:
            self._local_until = max(self._local_until, ts)

    def _until(self) -> float:
        if self._shared is not None:
            return float(self._shared.value)
        return self._local_until

    def begin(self) -> None:
        """Called before the robot speaks."""
        self._set_until(monotonic() + MAX_UTTERANCE_SEC)

    def end(self) -> None:
        """Called after espeak returns. Collapses the backstop down to just the tail."""
        target = monotonic() + self._tail_sec
        if self._shared is not None:
            with self._shared.get_lock():
                # Unconditional here, unlike _set_until: this SHORTENS the generous backstop to the
                # real tail now that the utterance is known to be over.
                self._shared.value = target
        else:
            self._local_until = target

    def muted(self) -> bool:
        return monotonic() < self._until()

    def remaining_sec(self) -> float:
        return max(0.0, self._until() - monotonic())


_GATE: Optional[SpeechGate] = None


def install_gate(gate: Optional[SpeechGate]) -> None:
    """Install the process-wide gate. Called by robotmain once the shared value exists."""
    global _GATE
    _GATE = gate


def get_gate() -> Optional[SpeechGate]:
    return _GATE


class VoiceSessionFlag:
    """Shared 'an OpenAI Realtime session currently owns the speaker/mic' flag.

    Plain set/clear is fine here, unlike SpeechGate's deadline: a Realtime session already has its
    own MAX_SESSION_SEC hard cap and a `finally` block that always clears this on the way out
    (crash or not), so there is no unbounded-stuck-on risk that would justify a deadline's added
    complexity. Safe to use with or without a shared value, same as SpeechGate.
    """

    def __init__(self, shared=None):
        self._shared = shared
        self._local_active = False

    def begin(self) -> None:
        if self._shared is not None:
            with self._shared.get_lock():
                self._shared.value = 1
        else:
            self._local_active = True

    def end(self) -> None:
        if self._shared is not None:
            with self._shared.get_lock():
                self._shared.value = 0
        else:
            self._local_active = False

    def active(self) -> bool:
        if self._shared is not None:
            return bool(self._shared.value)
        return self._local_active


_VOICE_SESSION: Optional[VoiceSessionFlag] = None


def install_voice_session_flag(flag: Optional[VoiceSessionFlag]) -> None:
    """Install the process-wide flag. Called by robotmain once the shared value exists."""
    global _VOICE_SESSION
    _VOICE_SESSION = flag


def get_voice_session_flag() -> Optional[VoiceSessionFlag]:
    return _VOICE_SESSION


class ListeningFlag:
    """Shared 'the wake-word listener may score the mic' switch (web UI mic button, `robo listen`).

    Default ON. While OFF both voice children keep DRAINING the mic -- the same shape as a muted
    SpeechGate, so the capture buffer never overflows -- but score nothing, and an open OpenAI
    Realtime session stops being sent mic audio (it then ends on its own silence timeout). That
    includes the voice `stop` command: with listening off, STOP is the web/CLI button only.
    Not persisted: every service start begins listening.
    """

    def __init__(self, shared=None):
        self._shared = shared
        self._local_enabled = True

    def set(self, enabled: bool) -> None:
        if self._shared is not None:
            with self._shared.get_lock():
                self._shared.value = 1 if enabled else 0
        else:
            self._local_enabled = bool(enabled)

    def enabled(self) -> bool:
        if self._shared is not None:
            return bool(self._shared.value)
        return self._local_enabled


_LISTENING: Optional[ListeningFlag] = None


def install_listening_flag(flag: Optional[ListeningFlag]) -> None:
    """Install the process-wide flag. Called by robotmain once the shared value exists."""
    global _LISTENING
    _LISTENING = flag


def get_listening_flag() -> Optional[ListeningFlag]:
    return _LISTENING


_PIPER_VOICE = None  # lazily loaded, see _get_piper_voice()


def _get_piper_voice():
    """Load config.PIPER_MODEL_PATH into onnxruntime once per process and keep it warm.

    Loading costs ~10-15s on a Pi 4 CPU -- paying that on the first speak() call after boot (and
    never again) is far better than the standalone `piper` CLI's shape, which builds a fresh
    onnxruntime session on every single invocation. Lazy rather than eager at import time so a
    TTS_ENGINE=ESPEAK robot (every robot, by default) never pays this cost or even imports piper.

    Not thread-safe against a concurrent second caller racing the first load, but nothing in this
    codebase calls speak() concurrently from two threads today (SpeechGate's docstring above is
    itself written assuming one utterance at a time).
    """
    global _PIPER_VOICE
    if _PIPER_VOICE is None:
        from piper import PiperVoice

        _PIPER_VOICE = PiperVoice.load(config.PIPER_MODEL_PATH, config_path=config.PIPER_MODEL_CONFIG_PATH)
    return _PIPER_VOICE


def _speak_piper(text: str, length_scale: Optional[float] = None) -> None:
    """Synthesize `text` with Piper and play it -- no WAV file ever touches disk.

    envoy.run can't carry this: its `data` stdin argument assumes a str (`bytes(self.data,
    "UTF-8")`, envoy/__init__.py), and it decodes subprocess output as text too
    (`universal_newlines=True`), which would corrupt a piped WAV. So this is a direct `subprocess`
    call instead -- the same escape hatch robot_support.py already uses for calls envoy can't make.
    Piper itself never touches a shell command line either: `text` goes in as a plain Python
    argument to the ONNX voice, not interpolated into anything -- no quoting exposure at all, unlike
    espeak below.
    """
    import io
    import wave

    voice = _get_piper_voice()
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        if length_scale is None:
            voice.synthesize_wav(text, wf)
        else:
            from piper import SynthesisConfig

            voice.synthesize_wav(text, wf, syn_config=SynthesisConfig(length_scale=length_scale))
    # paplay's --volume is linear, 65536 = 100% (config.PIPER_PLAYBACK_VOLUME's comment).
    volume = int(round(65536 * float(getattr(config, "PIPER_PLAYBACK_VOLUME", 1.0))))
    subprocess.run(["paplay", "--volume={}".format(volume)], input=buf.getvalue(), check=False)


def _sanitize(text: str) -> str:
    return str(text).replace('"', "").replace("`", "").replace("$", "")


_OPENAI_TTS_URL = "https://api.openai.com/v1/audio/speech"
_OPENAI_TTS_RATE = 24000  # response_format "pcm" is 24 kHz, 16-bit little-endian, mono
_OPENAI_TTS_CACHE: dict[str, bytes] = {}  # text -> gained PCM; status phrases repeat a lot
_OPENAI_TTS_CACHE_MAX = 128


def _openai_tts_pcm(text: str) -> bytes:
    """`text` in the Realtime agent's voice via OpenAI's speech endpoint, with the same
    OPENAI_REALTIME_OUTPUT_GAIN + soft limiter the live session applies, so both OpenAI paths
    play at one level. Raises on any failure; speak() falls back to the local engine."""
    cached = _OPENAI_TTS_CACHE.get(text)
    if cached is not None:
        return cached
    from urllib.request import Request, urlopen

    key = os.environ.get("OPENAI_API_KEY", "")
    if not key:
        raise RuntimeError("OPENAI_API_KEY not set")
    body = {
        "model": config.OPENAI_TTS_MODEL,
        "voice": config.OPENAI_REALTIME_VOICE,
        "input": text,
        "response_format": "pcm",
    }
    if config.OPENAI_TTS_INSTRUCTIONS:
        body["instructions"] = config.OPENAI_TTS_INSTRUCTIONS
    request = Request(
        _OPENAI_TTS_URL,
        data=json.dumps(body).encode("utf-8"),
        headers={"Authorization": "Bearer " + key, "Content-Type": "application/json"},
        method="POST",
    )
    with urlopen(request, timeout=config.OPENAI_TTS_TIMEOUT_SEC) as resp:
        pcm = resp.read()
    gain = float(config.OPENAI_REALTIME_OUTPUT_GAIN)
    if gain != 1.0 and pcm:
        import numpy as np

        from audio_openai_realtime import apply_gain_soft_limit

        samples, _limited = apply_gain_soft_limit(
            np.frombuffer(pcm, dtype="<i2").astype(np.int32), gain, float(config.OPENAI_REALTIME_LIMIT_KNEE),
        )
        pcm = samples.astype("<i2").tobytes()
    if len(_OPENAI_TTS_CACHE) >= _OPENAI_TTS_CACHE_MAX:
        _OPENAI_TTS_CACHE.clear()
    _OPENAI_TTS_CACHE[text] = pcm
    return pcm


def _speak_openai_tts(text: str) -> bool:
    """Play `text` in the OpenAI voice. False (logged) means the caller should use the local engine."""
    try:
        pcm = _openai_tts_pcm(text)
    except Exception:
        logger.warning("OpenAI TTS failed for %r, falling back to %s", text, config.TTS_ENGINE, exc_info=True)
        return False
    subprocess.run(
        ["paplay", "--raw", "--format=s16le", "--rate={}".format(_OPENAI_TTS_RATE), "--channels=1"],
        input=pcm,
        check=False,
    )
    return True


def speak(
    text: str,
    amplitude: Optional[int] = None,
    piper_text: Optional[str] = None,
    piper_length_scale: Optional[float] = None,
) -> None:
    """Say something, with the wake-word listener muted for the duration.

    `amplitude` defaults to `config.SPEECH_AMPLITUDE` (espeak's -a, 0-200) rather than the
    hardcoded 120 it used to be, resolved per call so a config_local.py override applies. No
    caller has ever passed it explicitly; the parameter stays for the odd one-off. Unused when
    `config.TTS_ENGINE` is PIPER -- Piper has no amplitude knob; its level is
    config.PIPER_PLAYBACK_VOLUME, applied at paplay. `piper_text` is a Piper-only respelling of
    `text` (OpenAI and espeak get `text`), and `piper_length_scale` (>1 = slower) slows one phrase
    whose consonants the small voice model swallows at normal speed; espeak ignores both.

    In OpenAI mode (config.AUDIO_INTERFACE) every line is spoken in the Realtime agent's voice via
    the speech endpoint, so the robot has one voice -- 2026-10-14 operator request, after a voice
    goto's "I have arrived" came out in Piper because the session had already closed. Any OpenAI
    failure (offline, no key) falls back to the local engine for that line.

    Every TTS call in the robot goes through here. That is the point: a gate that some callers
    bypass is not a gate, and before this existed there were 14 separate `envoy.run('espeak ...')`
    sites with no single place to hook. Same reasoning is why the Realtime-session check AND the
    TTS_ENGINE branch both live HERE rather than at each of robotmain.py's individual speak() call
    sites: those call sites should not need to know AUDIO_INTERFACE or TTS_ENGINE exist at all.
    """
    session = _VOICE_SESSION
    if session is not None and session.active():
        logger.info("speak() suppressed -- an OpenAI Realtime session owns the speaker: %r", text)
        return

    safe_text = _sanitize(text)
    gate = _GATE
    if gate is not None:
        gate.begin()
    try:
        if config.AUDIO_INTERFACE == config.AUDIO_INTERFACE_OPENAI_REALTIME and _speak_openai_tts(safe_text):
            return
        if config.TTS_ENGINE == config.TTS_ENGINE_PIPER:
            piper_safe = safe_text if piper_text is None else _sanitize(piper_text)
            _speak_piper(piper_safe, piper_length_scale)
        else:
            amp = config.SPEECH_AMPLITUDE if amplitude is None else amplitude
            envoy.run('espeak -a {} "{}"'.format(int(amp), safe_text))
    except Exception:
        logger.warning("%s TTS failed for %r", config.TTS_ENGINE, safe_text, exc_info=True)
    finally:
        if gate is not None:
            gate.end()


def play_clip(path, fallback_text: str) -> None:
    """Play a pre-rendered spoken WAV under the same rules as speak(): suppressed while an OpenAI
    Realtime session owns the speaker, wake-word listener muted for the duration. For lines whose
    delivery matters and must not vary per take -- gpt-4o-mini-tts follows tone `instructions`
    unevenly, and speak()'s cache then replays whichever take came first all session (2026-10-15,
    halloween's scary "Boo! I am a ghost!"). Missing file or paplay failure -> speak(fallback_text)."""
    session = _VOICE_SESSION
    if session is not None and session.active():
        logger.info("play_clip() suppressed -- an OpenAI Realtime session owns the speaker: %s", path)
        return
    if not os.path.isfile(path):
        logger.warning("speech clip missing: %s, speaking %r instead", path, fallback_text)
        speak(fallback_text)
        return
    gate = _GATE
    if gate is not None:
        gate.begin()
    try:
        returncode = subprocess.run(["paplay", str(path)], check=False).returncode
    except Exception:
        logger.warning("speech clip playback failed: %s", path, exc_info=True)
        returncode = -1
    finally:
        if gate is not None:
            gate.end()
    if returncode != 0:
        logger.warning("speech clip paplay exited %s: %s, speaking %r instead", returncode, path, fallback_text)
        speak(fallback_text)
