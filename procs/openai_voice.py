# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""OpenAI Realtime voice agent, in its own process.

WHY THIS IS A SEPARATE MODULE FROM procs/wakeword.py
------------------------------------------------------
This child does NOT put anything on `audioQueue` the way `wakeword_main` does. The wakeword child's
entire cross-process contract is `out_queue.put(<int command id>)` -- that works because
openwakeword only ever produces one of a handful of fixed ids. This process's output isn't one of a
fixed set of ids; it's whatever raw token string the Realtime session's `run_command` tool call
constructed (e.g. "SPIN 90", "GOTO 0"). Those need `test_injector.py`'s regex/table parsers, which
only run inside `test_injector._fifo_loop`'s read side -- so this process writes straight to the
same command FIFO `robo`/the web UI already use, exactly like a voice-driven `robo` CLI. Nothing
about `audioQueue`, `test_injector.py`'s dispatch tables, or `robotmain.py`'s command-dispatch chain
needs to know this process exists.

That also means no `rebuild` hook is needed when `procs/supervisor.py` restarts this child after a
crash: unlike the wakeword child, nothing here holds a queue reference that a killed child could
leave in a bad state for the replacement to inherit.
"""

from __future__ import annotations

from robot_logging import get_logger

logger = get_logger("procs/openai_voice")


def openai_voice_main(
    speech_gate_value=None, fifo_path=None, voice_session_flag_value=None, listening_value=None
) -> None:
    """Child entry point. Heavy imports (alsaaudio, openwakeword, websockets) happen INSIDE
    audio_openai_realtime, imported here rather than at this module's top level, so the parent
    (robotmain.py) never loads any of them under spawn -- same discipline procs/wakeword.py uses.
    """
    from audio_openai_realtime import run_wake_and_session_loop
    from robot_speech import ListeningFlag, SpeechGate, VoiceSessionFlag

    gate = SpeechGate(shared=speech_gate_value) if speech_gate_value is not None else None
    if gate is None:
        logger.warning("no speech gate supplied -- the robot can trigger its OWN wake word")

    session_flag = (
        VoiceSessionFlag(shared=voice_session_flag_value)
        if voice_session_flag_value is not None
        else None
    )
    if session_flag is None:
        logger.warning(
            "no voice-session flag supplied -- robotmain's own speak()/wait-timeout won't know a "
            "Realtime session is active"
        )

    logger.info("OpenAI Realtime voice agent starting in its own process")
    listening = ListeningFlag(shared=listening_value) if listening_value is not None else None
    run_wake_and_session_loop(
        gate=gate, fifo_path=fifo_path, session_flag=session_flag, listening=listening
    )
