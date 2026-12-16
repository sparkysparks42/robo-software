# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""OpenAI Realtime API voice agent -- the alternate audio interface selected by
`config.AUDIO_INTERFACE = AUDIO_INTERFACE_OPENAI_REALTIME`.

WHY THIS EXISTS
----------------
`audio_pipeline.py` understands voice only through openwakeword: each recognized phrase is its own
trained model that maps straight to a hardcoded command id. This module replaces the CONVERSATION
half of that with an OpenAI Realtime API session that understands arbitrary phrasing, while
deliberately keeping the same local wake-word TRIGGER (`audio_pipeline.py`'s "rowbow" model) as the
gate that opens a session -- the operator explicitly rejected an always-open, server-VAD-only
session, to keep API connection time (and cost) bounded to real interactions.

THE "NO HARDCODED COMMANDS" REQUIREMENT
-----------------------------------------
The model gets two COMMAND tools, `list_commands` and `run_command`, plus two read-only SENSE tools,
`get_status` (battery/tilt/heading/state, from the web server's /imu) and `look` (one camera frame,
from /snapshot.jpg, handed to the model as an image). The sense tools exist because those two things
are HTTP reads, not FIFO tokens, so `run_command` can never reach them. Neither command tool's
definition mentions a specific command by name. `list_commands` introspects the robot's own
live command catalog (`command_catalog.py`, which itself reads `robo`'s usage text and
`test_injector.COMMAND_NAME_MAP` -- not a copy). `run_command` writes a raw token straight to the
same FIFO `robo`/the web UI already use, and `test_injector.parse_fifo_command` -- the SAME
validator the real FIFO loop uses -- decides accept/reject. A command added anywhere in the
existing `config.py` -> `test_injector.py` -> `robotmain.py` -> `robo` pipeline becomes voice
callable with ZERO changes to this file.

WHAT RUNS WHERE
----------------
- The wake-word TRIGGER reuses `audio_pipeline.py`'s mic-detection and openwakeword-scoring
  machinery, restricted to just the "rowbow" model (see `voice_command_catalog.build_wakeword_model_
  paths(..., models=("rowbow",))`) -- the other 7 per-phrase direct-command models are not loaded in
  this mode; they are redundant once general understanding exists downstream, and each one is a
  potential new instance of the 2026-08-03 self-hearing bug (see `robot_speech.py`).
- On trigger: write WAKEUP to the FIFO first (mirrors what every `robo <mode-command>` already does
  before its real command -- most commands only dispatch in STATE_WAITING_COMMAND, which WAKEUP/
  OWW_COMMAND_ROBO enters), then hand the mic over to one bounded `RealtimeSession` for the
  interaction. There is exactly one mic reader in this process at any time -- while a session is
  open it feeds the session, not the wake-word scorer, which is what "pause local listening during a
  session" means in practice, with no extra flag needed.
- The session ends on its own after `OPENAI_REALTIME_SILENCE_TIMEOUT_SEC` of inactivity or the hard
  `OPENAI_REALTIME_MAX_SESSION_SEC` cap, whichever comes first, and wake-word scoring resumes.

WHAT HAS NOT BEEN LIVE-TESTED
------------------------------
No OPENAI_API_KEY was available in the session that wrote this file, and an AI agent cannot itself
speak into a microphone or listen to a robot's speaker -- so the exact Realtime API wire behavior
(session.update shape, function-call event sequence, audio codec/rate acceptance) is implemented
against the current public API reference as fetched 2026-09-11, not against a live socket. The
`OPENAI_REALTIME_INPUT_RATE`/`OPENAI_REALTIME_OUTPUT_*` constants below are the most likely place a
real session will disagree with this code on the first live run -- read the error the API sends
back in `session.update`'s ack / the first `error` event, and adjust here. Everything downstream of
"the session already speaks PCM16 to us" (the tool-call plumbing, the FIFO write, the catalog) is
independently exercised by the real, running `robotmain.py`/`test_injector.py` and does not
depend on the wire format being right on the first try.
"""

from __future__ import annotations

import asyncio
import base64
import json
import logging
import math
import os
import tempfile
import threading
from time import monotonic
from typing import Optional

import numpy as _np

from robot_logging import get_logger

logger = get_logger("audio_openai_realtime")

# The websockets library logs every frame (including base64 audio payloads) at DEBUG by
# default, which floods the journal -- confirmed live 2026-09-11. This is the only place that
# needs quieting; robot_logging's own handlers are untouched.
logging.getLogger("websockets").setLevel(logging.WARNING)

REALTIME_WS_URL_TEMPLATE = "wss://api.openai.com/v1/realtime?model={model}"

# What the Realtime API's session.update example asks for on the input side (2026-09-11 API
# reference). If a live session rejects this, the error event's message is the source of truth, not
# this comment.
OPENAI_REALTIME_INPUT_RATE = 24000
OPENAI_REALTIME_OUTPUT_RATE = 24000

SYSTEM_INSTRUCTIONS = (
    "You ARE the robot -- not an assistant that controls a robot, not a voice interface bolted onto "
    "one. There is no separate robot to refer to. Speak entirely in first person ('I', 'me', 'my') "
    "about your own body and actions. Never say \"the robot\" or talk about yourself in the third "
    "person, and never describe yourself as software, an AI, or a voice interface.\n\n"
    "You do not know what you can physically do until you call list_commands -- always call it if "
    "you are not already certain of the exact command token for what the person just asked, and "
    "re-call it if run_command rejects a token you tried. Keep spoken replies short. When a request "
    "is ambiguous (e.g. a tag id you don't know), ask a brief clarifying question instead of "
    "guessing. When run_command accepts a token, tell the person briefly what you're doing (in your "
    "own voice and style, not the raw token syntax); when it's rejected, tell them why in plain "
    "language.\n\n"
    "To check your battery, tilt, heading or what you're currently doing, call get_status -- it is "
    "not a run_command token, so never try to send one for it. To see your surroundings, call look; "
    "you receive one fresh picture from your own camera and should describe or reason about what "
    "you see in your own words. To look somewhere else, first aim your camera using the cam "
    "commands from list_commands, give it a moment to move, then call look again. Only your "
    "latest look reflects what's in front of you now."
)

TOOL_DEFINITIONS = [
    {
        "type": "function",
        "name": "list_commands",
        "description": (
            "Get the robot's current, live list of voice-callable commands and exactly how to "
            "phrase each one as a run_command token. Call this whenever you are not already certain "
            "of the exact token for what the person is asking, including after a run_command "
            "rejection. This list can change over time -- never rely on a previous call's result "
            "from an earlier session."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
    {
        "type": "function",
        "name": "run_command",
        "description": (
            "Send a single raw command token to the robot, exactly as described by list_commands "
            "(e.g. 'WAKEUP', 'LIST_COMMANDS', 'SPIN 90', 'GOTO 0'). Returns whether it was accepted "
            "and, if not, why -- read the reason and correct the token rather than guessing again."
        ),
        "parameters": {
            "type": "object",
            "properties": {
                "token": {
                    "type": "string",
                    "description": "The exact command token, per list_commands' translation rule.",
                }
            },
            "required": ["token"],
        },
    },
    {
        "type": "function",
        "name": "get_status",
        "description": (
            "Read your own current status: battery percentage and voltage, tilt in degrees and "
            "whether you are upright, compass-style heading in degrees (clockwise, 0 at power-on), "
            "and what state you are in (idle, exploring, etc). Read-only and instant; use it any "
            "time the person asks how you are doing. This is NOT a run_command token."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
    {
        "type": "function",
        "name": "look",
        "description": (
            "Take one picture with your own camera right now and see it. The image arrives right "
            "after this call returns; describe or reason about it for the person (what's in front "
            "of you, obstacles, people, objects, a tag). It shows only the direction the camera is "
            "currently pointed -- aim it first with the cam commands from list_commands if needed."
        ),
        "parameters": {"type": "object", "properties": {}, "required": []},
    },
]

SENSE_HTTP_TIMEOUT_SEC = 3.0


def default_fifo_path() -> str:
    """Same default/override resolution test_injector.commandInjectorThread already uses."""
    default_fifo = os.path.join(tempfile.gettempdir(), "robo_cmd.pipe")
    return os.getenv("ROBO_CMD_FIFO", default_fifo)


def tool_list_commands() -> str:
    import command_catalog

    return command_catalog.build_catalog_text()


def tool_run_command(token: str, fifo_path: Optional[str] = None) -> dict:
    """Validate `token` exactly the way the real FIFO loop would, then send it for real if valid.

    test_injector.parse_fifo_command is the SAME function test_injector._fifo_loop calls on every
    line read from the FIFO -- this is not a second implementation of command validity, it's the
    real one, imported live.
    """
    from test_injector import parse_fifo_command

    text = (token or "").strip()
    if not text:
        return {"accepted": False, "reason": "empty token"}

    parsed = parse_fifo_command(text)
    if parsed is None:
        return {
            "accepted": False,
            "reason": (
                f"'{text}' is not a recognized command right now. Call list_commands for the "
                "current catalog and exact token syntax, then try again."
            ),
        }

    path = fifo_path or default_fifo_path()
    try:
        with open(path, "w") as f:
            f.write(text + "\n")
    except OSError as err:
        logger.warning("run_command: failed writing token=%r to fifo=%s: %s", text, path, err)
        return {"accepted": False, "reason": f"internal error writing to the command pipe: {err}"}

    logger.info("run_command: sent token=%r resolved=%r", text, parsed)
    return {"accepted": True, "resolved": repr(parsed)}


def _web_base_url() -> str:
    import config

    port = os.getenv("ROBO_WEB_PORT") or str(config.VIDEO_STREAM_PORT)
    return f"http://localhost:{port}"


def _http_get(path: str) -> bytes:
    from urllib.request import urlopen

    with urlopen(_web_base_url() + path, timeout=SENSE_HTTP_TIMEOUT_SEC) as resp:
        return resp.read()


def tool_get_status() -> dict:
    """Summarize the web server's /imu payload (the same one `robo get-status` prints)."""
    try:
        d = json.loads(_http_get("/imu"))
    except Exception as err:
        logger.warning("get_status: could not read /imu: %s", err)
        return {"ok": False, "reason": f"could not read my own status: {err}"}

    out: dict = {"ok": True, "state": d.get("state_name", "unknown")}
    batt = d.get("battery") or {}
    if d.get("battery_ok") and batt.get("percent") is not None:
        out["battery_percent"] = round(float(batt["percent"]))
        out["battery_voltage_v"] = round(float(batt.get("voltage_v", 0.0)), 2)
    else:
        out["battery"] = "unavailable"
    if d.get("ok"):
        out["tilt_deg"] = round(float(d.get("tilt_deg", 0.0)), 1)
        out["tip_state"] = d.get("tip_state", "unknown")
        out["heading_deg"] = round(float(d.get("heading_deg", 0.0)), 1)
    else:
        out["tilt_and_heading"] = "unavailable"
    return out


def tool_look() -> tuple[dict, Optional[bytes]]:
    """Fetch one camera frame. Returns (tool result dict, jpeg bytes or None)."""
    try:
        jpeg = _http_get("/snapshot.jpg")
    except Exception as err:
        logger.warning("look: could not fetch /snapshot.jpg: %s", err)
        return {"ok": False, "reason": f"my camera isn't giving me a picture right now: {err}"}, None
    if not jpeg:
        return {"ok": False, "reason": "my camera returned an empty picture"}, None
    logger.info("look: captured snapshot, %d bytes", len(jpeg))
    return {"ok": True, "note": "the picture follows as the next message"}, jpeg


def _dispatch_tool(name: str, arguments_json: str, fifo_path: Optional[str]) -> str:
    try:
        args = json.loads(arguments_json) if arguments_json else {}
    except json.JSONDecodeError:
        args = {}
    if name == "list_commands":
        return tool_list_commands()
    if name == "run_command":
        result = tool_run_command(args.get("token", ""), fifo_path=fifo_path)
        return json.dumps(result)
    if name == "get_status":
        return json.dumps(tool_get_status())
    return json.dumps({"accepted": False, "reason": f"unknown tool {name!r}"})


class RealtimeSession:
    """One bounded OpenAI Realtime API episode: connect, stream audio both ways, run tool calls,
    then end. A new instance is created per wake-word trigger -- nothing here is reused across
    episodes, matching the "bounded session, not an always-open connection" design decision.
    """

    def __init__(
        self,
        api_key: str,
        model: str,
        voice: str,
        fifo_path: Optional[str],
        max_session_sec: float,
        silence_timeout_sec: float,
        speak_chunk_fn,
        persona: str = "",
        transcription_model: str = "",
    ):
        self._api_key = api_key
        self._model = model
        self._voice = voice
        self._fifo_path = fifo_path
        self._max_session_sec = max_session_sec
        self._silence_timeout_sec = silence_timeout_sec
        self._speak_chunk_fn = speak_chunk_fn  # called with raw PCM16 bytes to play out loud
        self._persona = persona  # style-only, layered on top of SYSTEM_INSTRUCTIONS below
        # Non-empty: the session transcribes what the mic sent, and the log shows what it heard and said.
        self._transcription_model = transcription_model
        self._ws = None
        self._pending_calls: dict[str, str] = {}  # call_id -> name, for the args-accumulation phase
        self._call_args: dict[str, list[str]] = {}

    async def run(self, mic_chunks: "asyncio.Queue[Optional[bytes]]") -> None:
        import websockets

        url = REALTIME_WS_URL_TEMPLATE.format(model=self._model)
        headers = {"Authorization": f"Bearer {self._api_key}"}
        start_ts = monotonic()
        last_activity_ts = start_ts

        async with websockets.connect(url, additional_headers=headers, max_size=None) as ws:
            self._ws = ws
            await self._send(
                {
                    "type": "session.update",
                    "session": {
                        "type": "realtime",
                        "model": self._model,
                        "output_modalities": ["audio"],
                        "instructions": (
                            (
                                self._persona
                                + "\n\nStay fully in this voice and persona for every reply, "
                                "including short acknowledgements -- it is who you are, not a "
                                "style note.\n\n"
                                + SYSTEM_INSTRUCTIONS
                            )
                            if self._persona
                            else SYSTEM_INSTRUCTIONS
                        ),
                        "audio": {
                            "input": {
                                "format": {"type": "audio/pcm", "rate": OPENAI_REALTIME_INPUT_RATE},
                                "turn_detection": {"type": "semantic_vad"},
                                **(
                                    {"transcription": {"model": self._transcription_model}}
                                    if self._transcription_model
                                    else {}
                                ),
                            },
                            "output": {
                                "format": {"type": "audio/pcm", "rate": OPENAI_REALTIME_OUTPUT_RATE},
                                "voice": self._voice,
                            },
                        },
                        "tools": TOOL_DEFINITIONS,
                        "tool_choice": "auto",
                    },
                }
            )

            # Speak first, once, right when the session opens -- this replaces espeak's old
            # "Yes how Can I help You" wake acknowledgment (now suppressed via VoiceSessionFlag;
            # operator's explicit call: no espeak confirmation needed at all as long as the AI
            # agent's own voice responds when the wake word fires). A plain response.create with
            # no prior user input would otherwise have nothing to respond to, so this one response
            # gets its own one-off instructions rather than relying on SYSTEM_INSTRUCTIONS alone.
            greeting_instructions = (
                (self._persona + "\n\n") if self._persona else ""
            ) + (
                "You ARE the robot, speaking in first person, never in the third person. "
                "The wake word just fired and this session has only just opened -- the person "
                "hasn't said anything yet. Greet them very briefly and naturally in your own "
                "voice, e.g. \"Yes, how can I help?\" Do not call any tool for this."
            )
            await self._send(
                {
                    "type": "response.create",
                    "response": {"instructions": greeting_instructions},
                }
            )

            sender_done = asyncio.Event()

            async def pump_mic():
                while True:
                    chunk = await mic_chunks.get()
                    if chunk is None:
                        sender_done.set()
                        return
                    await self._send(
                        {
                            "type": "input_audio_buffer.append",
                            "audio": base64.b64encode(chunk).decode("ascii"),
                        }
                    )

            sender_task = asyncio.create_task(pump_mic())
            try:
                while True:
                    now = monotonic()
                    if now - start_ts > self._max_session_sec:
                        logger.info("realtime session: hard MAX_SESSION_SEC cap reached, closing")
                        return
                    if now - last_activity_ts > self._silence_timeout_sec:
                        logger.info("realtime session: SILENCE_TIMEOUT_SEC reached, closing")
                        return
                    try:
                        raw = await asyncio.wait_for(ws.recv(), timeout=1.0)
                    except asyncio.TimeoutError:
                        continue
                    last_activity_ts = monotonic()
                    handled = await self._handle_event(json.loads(raw))
                    if handled == "session_over":
                        return
            finally:
                sender_task.cancel()

    async def _send(self, event: dict) -> None:
        assert self._ws is not None, "_send() called before run() established a connection"
        await self._ws.send(json.dumps(event))

    async def _handle_event(self, event: dict) -> Optional[str]:
        etype = event.get("type", "")

        if etype == "response.output_audio.delta":
            delta_b64 = event.get("delta")
            if delta_b64 and self._speak_chunk_fn is not None:
                self._speak_chunk_fn(base64.b64decode(delta_b64))
            return None

        if etype == "error":
            logger.warning("realtime session error event: %s", event.get("error"))
            return None

        if etype == "input_audio_buffer.speech_started":
            logger.info("realtime session: speech started in the mic audio")
            return None

        if etype == "conversation.item.input_audio_transcription.completed":
            logger.info("realtime session heard: %r", event.get("transcript", ""))
            return None

        if etype in ("response.output_audio_transcript.done", "response.audio_transcript.done"):
            logger.info("realtime session said: %r", event.get("transcript", ""))
            return None

        if etype == "response.done":
            output = ((event.get("response") or {}).get("output")) or []
            answered_any_call = False
            for item in output:
                if item.get("type") != "function_call":
                    continue
                call_id = item.get("call_id")
                name = item.get("name", "")
                arguments = item.get("arguments", "")
                logger.info("realtime session tool call: %s %s", name, arguments)
                jpeg: Optional[bytes] = None
                if name == "look":
                    look_result, jpeg = await asyncio.to_thread(tool_look)
                    result_json = json.dumps(look_result)
                else:
                    result_json = await asyncio.to_thread(
                        _dispatch_tool, name, arguments, self._fifo_path
                    )
                await self._send(
                    {
                        "type": "conversation.item.create",
                        "item": {
                            "type": "function_call_output",
                            "call_id": call_id,
                            "output": result_json,
                        },
                    }
                )
                if jpeg is not None:
                    data_url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
                    await self._send(
                        {
                            "type": "conversation.item.create",
                            "item": {
                                "type": "message",
                                "role": "user",
                                "content": [
                                    {
                                        "type": "input_text",
                                        "text": "(This is the picture from your own camera, taken just now.)",
                                    },
                                    {"type": "input_image", "image_url": data_url},
                                ],
                            },
                        }
                    )
                answered_any_call = True
            # One response.create for the whole batch: the model can issue several tool calls in a
            # single turn, and a second response.create while the first is still active is rejected.
            if answered_any_call:
                await self._send({"type": "response.create"})
            return None

        return None


def _resample_thread_bridge(
    mic_stream,
    read_chunk_frames: int,
    native_rate: int,
    target_rate: int,
    loop: asyncio.AbstractEventLoop,
    out_queue: "asyncio.Queue[Optional[bytes]]",
    stop_event: threading.Event,
    gate=None,
    listening=None,
) -> None:
    """Blocking mic reads happen on a plain thread; each chunk is handed to the asyncio loop via
    call_soon_threadsafe, same separation-of-concerns audio_pipeline.py's process boundary uses
    (blocking I/O never shares a thread/loop with anything else that needs to stay responsive).

    Live-tested 2026-09-11 (against the PyAudio-backed mic stream that predated the 2026-09-23
    alsaaudio migration): the USB mic only opens at its native rate (config.RATE, 16000 -- the same
    rate the wake-trigger stream already uses successfully) -- opening it directly at
    OPENAI_REALTIME_INPUT_RATE (24000) raised OSError -9985 "Device unavailable" from PortAudio's
    ALSA hostapi, a hardware/driver rate limit rather than anything PyAudio-specific. So capture
    happens at native_rate and each chunk is resampled up to target_rate with stdlib audioop.ratecv
    (mono 16-bit, no extra dependency) before being queued -- exactly the fallback this module's own
    docstring already called for.

    REAL BUG FOUND LIVE ON ROBOT1 (2026-09-11): this session has no acoustic echo cancellation --
    the mic and speaker are two physical devices in the same open room, not a headset. Without
    gating, every chunk read here is forwarded to OpenAI unconditionally, INCLUDING the tail end of
    the session's own TTS audio playing out of the speaker at that exact moment, which the model
    then hears as a new user turn and responds to -- the robot ends up talking to itself. `gate` is
    the SAME SpeechGate `_run_one_session`'s `speak_chunk` already calls `.begin()`/`.end()` on for
    every chunk played (that half was always correct); the missing half was checking `gate.muted()`
    here, on the input side, exactly the way `audio_pipeline.CheckForAudioCommand` already does for
    the openwakeword listener. The mic is still drained every cycle regardless (skipping the read
    would overflow the capture buffer) -- only the forward-to-OpenAI step is skipped while muted.
    """
    import audioop

    resample_state = None
    while not stop_event.is_set():
        try:
            chunk = mic_stream.read(read_chunk_frames, exception_on_overflow=False)
        except Exception as err:
            logger.warning("session mic read failed: %s", err)
            break
        if gate is not None and gate.muted():
            continue
        # Listening switched off mid-session: stop sending the mic; the session then ends on its
        # own OPENAI_REALTIME_SILENCE_TIMEOUT_SEC.
        if listening is not None and not listening.enabled():
            continue
        if native_rate != target_rate:
            chunk, resample_state = audioop.ratecv(
                chunk, 2, 1, native_rate, target_rate, resample_state
            )
        loop.call_soon_threadsafe(out_queue.put_nowait, chunk)
    loop.call_soon_threadsafe(out_queue.put_nowait, None)


def _open_speaker_stream(device_name: str = ""):
    """Open the TTS playback stream, following the system default sink unless pinned.

    Opens audio_pipeline.ALSA_DEFAULT_DEVICE (ALSA's "default" PCM) unless `device_name` is set.
    "default" chains through to pulse -> whatever PipeWire's default sink is -- deliberately the
    SAME routing espeak/robot_speech.speak() has always used, so `wpctl set-default` moves every
    audio path on the robot at once (robot1's USB speaker, 2026-09-13).

    This used to hardcode a match on "Headphones" (written for a headphone-jack robot). On any
    robot that has a headphone jack that match wins unconditionally, so the Realtime voice kept
    coming out of the jack while espeak correctly followed the new default sink. Pass
    `config.AUDIO_OUTPUT_DEVICE_NAME` only to pin this path on purpose.

    2026-09-23: migrated off PyAudio/PortAudio to alsaaudio, which opens exactly the ALSA PCM name
    it's given via snd_pcm_open() -- unlike PyAudio(), it never hint-enumerates every other named
    PCM type first (see AlsaPcmStream's docstring), so AUDIO_OUTPUT_DEVICE_NAME is now a LITERAL
    ALSA device name ("hw:4,0", "plughw:4,0", ...), not a substring matched against PortAudio's
    device list -- there's no PortAudio device list to search any more.
    """
    import alsaaudio

    from audio_pipeline import ALSA_DEFAULT_DEVICE, AlsaPcmStream

    device = device_name or ALSA_DEFAULT_DEVICE
    periodsize = int(OPENAI_REALTIME_OUTPUT_RATE * 0.1)
    logger.info("speaker stream device=%r", device)
    pcm = alsaaudio.PCM(
        alsaaudio.PCM_PLAYBACK,
        alsaaudio.PCM_NORMAL,
        channels=1,
        rate=OPENAI_REALTIME_OUTPUT_RATE,
        format=alsaaudio.PCM_FORMAT_S16_LE,
        periodsize=periodsize,
        device=device,
    )
    return AlsaPcmStream(pcm, periodsize=periodsize, frame_bytes=0, error_cls=alsaaudio.ALSAAudioError)


def apply_gain_soft_limit(samples, gain: float, knee: float):
    """Scale int16-range samples by `gain`, passing anything below `knee` (fraction of full scale)
    straight through and rounding anything above it toward full scale with tanh instead of
    hard-clipping. Continuous with slope 1 at the knee, never exceeds int16, never wraps.
    Returns (int32 samples, count of samples that crossed the knee)."""
    full = 32767.0
    threshold = full * knee
    scaled = samples.astype(_np.float64) * gain
    mag = _np.abs(scaled)
    over = mag > threshold
    if over.any():
        span = full - threshold
        mag[over] = threshold + span * _np.tanh((mag[over] - threshold) / span)
        scaled = _np.sign(scaled) * mag
    out = _np.clip(_np.round(scaled), -32768, 32767).astype(_np.int32)
    return out, int(_np.count_nonzero(over))


def _run_one_session(
    gate, fifo_path: Optional[str], config, mic_stream, session_flag=None, listening=None
) -> None:
    """`mic_stream` is the SAME already-open stream run_wake_and_session_loop uses for wake-word
    scoring -- deliberately not closed and reopened here.

    Live-tested 2026-09-11: closing the wake-trigger stream and immediately opening a second
    stream on the same physical USB device (even at the identical rate/format) raised OSError
    -9985 "Device unavailable" from PortAudio's ALSA hostapi every time, reproduced 3x -- a
    device-busy race on release, not a format/rate problem (the mic-rate fix above was necessary
    but not sufficient). Reusing the one stream that is already open and known-good sidesteps the
    race entirely instead of chasing a close/reopen delay: run_wake_and_session_loop's own read
    loop is paused for the duration of this function (the reader thread below is the only thing
    calling .read() while a session is open), so there is never a concurrent-read hazard.
    """
    api_key = os.environ.get("OPENAI_API_KEY", "").strip()
    if not api_key:
        logger.error(
            "OPENAI_API_KEY is not set -- cannot open a Realtime session. Set it as a real "
            "environment variable (not config_local.py); see robot-configs/config_local.py.example."
        )
        return

    speaker_stream = _open_speaker_stream(getattr(config, "AUDIO_OUTPUT_DEVICE_NAME", ""))

    # The ONLY software gain stage on this path. espeak has `-a` (config.SPEECH_AMPLITUDE); the
    # Realtime API has no volume/level parameter of any kind in its session config, so the model's
    # audio arrives at whatever level it arrives at and the only local knobs are the output sink
    # and this. Default 1.0 = byte-identical to before. `peak` is tracked so the next real session
    # LOGS the actual headroom instead of leaving the right gain to guesswork -- see the
    # session-end log line below before raising this.
    gain = float(getattr(config, "OPENAI_REALTIME_OUTPUT_GAIN", 1.0) or 1.0)
    knee = float(getattr(config, "OPENAI_REALTIME_LIMIT_KNEE", 0.75))
    peak = {"value": 0, "limited": 0}

    def speak_chunk(pcm_bytes: bytes) -> None:
        if gate is not None:
            gate.begin()
        try:
            samples = _np.frombuffer(pcm_bytes, dtype="<i2").astype(_np.int32)
            if samples.size:
                if gain != 1.0:
                    samples, limited = apply_gain_soft_limit(samples, gain, knee)
                    peak["limited"] += limited
                peak["value"] = max(peak["value"], int(_np.abs(samples).max()))
                pcm_bytes = samples.astype("<i2").tobytes()
            speaker_stream.write(pcm_bytes)
        finally:
            if gate is not None:
                gate.end()

    loop = asyncio.new_event_loop()
    mic_queue: "asyncio.Queue[Optional[bytes]]" = asyncio.Queue()
    stop_event = threading.Event()
    reader = threading.Thread(
        target=_resample_thread_bridge,
        args=(
            mic_stream,
            config.CHUNK,
            config.RATE,
            OPENAI_REALTIME_INPUT_RATE,
            loop,
            mic_queue,
            stop_event,
        ),
        kwargs={"gate": gate, "listening": listening},
        daemon=True,
    )

    session = RealtimeSession(
        api_key=api_key,
        model=config.OPENAI_REALTIME_MODEL,
        voice=config.OPENAI_REALTIME_VOICE,
        fifo_path=fifo_path,
        max_session_sec=config.OPENAI_REALTIME_MAX_SESSION_SEC,
        silence_timeout_sec=config.OPENAI_REALTIME_SILENCE_TIMEOUT_SEC,
        speak_chunk_fn=speak_chunk,
        persona=getattr(config, "OPENAI_REALTIME_PERSONA", ""),
        transcription_model=(
            config.OPENAI_REALTIME_TRANSCRIPTION_MODEL if config.OPENAI_REALTIME_LOG_TRANSCRIPTS else ""
        ),
    )

    reader.start()
    try:
        loop.run_until_complete(session.run(mic_queue))
    except Exception:
        logger.warning("realtime session ended with an error", exc_info=True)
    finally:
        stop_event.set()
        reader.join(timeout=2.0)
        loop.close()
        try:
            speaker_stream.stop_stream()
            speaker_stream.close()
        except Exception:
            pass
        if peak["value"]:
            # Headroom in dBFS against int16 full scale: -6 means the gain could roughly double
            # before clipping, 0 means it is already there. Logged once per session.
            headroom_db = 20.0 * math.log10(peak["value"] / 32767.0)
            logger.info(
                "realtime playback level: peak=%d (%.1f dBFS) gain=%.2f limited_samples=%d",
                peak["value"],
                headroom_db,
                gain,
                peak["limited"],
            )
        if session_flag is not None:
            session_flag.end()


def run_wake_and_session_loop(
    gate=None, fifo_path: Optional[str] = None, session_flag=None, listening=None
) -> None:
    """Outer loop: score only the 'rowbow' wake model, write WAKEUP + open a RealtimeSession on
    trigger, resume scoring once the session ends. Retry-on-init-failure mirrors
    audio_pipeline.audioThread's own pattern.
    """
    import numpy as np
    import openwakeword
    from openwakeword.model import Model

    import config
    from audio_pipeline import initMicrophone
    from voice_command_catalog import build_wakeword_model_paths
    from wake_detector import WakeWordDetector, make_vad

    path = fifo_path or default_fifo_path()
    repo_root = __import__("pathlib").Path(__file__).resolve().parent

    while True:
        try:
            mic_stream = initMicrophone()
            openwakeword.utils.download_models()
            model = Model(wakeword_models=build_wakeword_model_paths(repo_root, models=("rowbow",)))
            detector = WakeWordDetector.from_config(config)
            vad = make_vad(config)
            logger.info("openai voice agent: wake-trigger model ready (rowbow only)")
            break
        except Exception as err:
            logger.warning("openai voice agent: wake-trigger init failed, retrying in 5s: %s", err)
            from time import sleep as _sleep

            _sleep(5)

    muted_state = {"was_muted": False}
    while True:
        try:
            raw = mic_stream.read(config.CHUNK, exception_on_overflow=True)
        except Exception:
            logger.warning("openai voice agent: wake mic overflow, continuing")
            continue

        if (gate is not None and gate.muted()) or (listening is not None and not listening.enabled()):
            muted_state["was_muted"] = True
            continue
        if muted_state.get("was_muted"):
            muted_state["was_muted"] = False
            model.reset()
            detector.reset()
            if vad is not None:
                vad.reset()
            continue

        audiobuf = np.frombuffer(raw, dtype=np.int16)
        speech = vad(audiobuf) if vad is not None else True
        prediction = model.predict(audiobuf)
        kind = detector.update(
            prediction.get("rowbow", 0.0), speech=speech, vad_score=vad.recent_max if vad is not None else 0.0
        )
        if kind is None:
            continue

        logger.info("openai voice agent: wake trigger fired (%s, score=%.3f)", kind, prediction["rowbow"])
        model.reset()
        if session_flag is not None:
            session_flag.begin()
        tool_run_command("WAKEUP", fifo_path=path)

        # Same stream stays open across the session -- see _run_one_session's docstring for why
        # closing and reopening it here caused a reproducible device-busy failure.
        _run_one_session(gate, path, config, mic_stream, session_flag=session_flag, listening=listening)

        model.reset()
        detector.reset()
        if vad is not None:
            vad.reset()
