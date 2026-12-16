# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from pathlib import Path
from time import monotonic, sleep

import numpy as np
import openwakeword
from openwakeword.model import Model

import config as _config
from config import (
    CHUNK,
    GOTO_DIGIT_WINDOW_SEC,
    OWW_COMMAND_APRIL,
    OWW_COMMAND_ESCAPE,
    OWW_COMMAND_EXPLORE,
    OWW_COMMAND_GET_STATUS,
    OWW_COMMAND_GOTO,
    OWW_COMMAND_LINE,
    OWW_COMMAND_LIST_COMMANDS,
    OWW_COMMAND_MAP,
    OWW_COMMAND_RELOCALIZE,
    OWW_COMMAND_ROBO,
    OWW_COMMAND_SCAN,
    OWW_COMMAND_SLEEP,
    OWW_COMMAND_STOP,
    RATE,
)
from robot_logging import get_logger
from voice_command_catalog import VOICE_GOTO_DIGIT_WORDS, build_wakeword_model_paths
from wake_detector import WakeWordDetector, make_vad

logger = get_logger("audio_pipeline")

CHANNELS = 1

# ALSA PCM name both the mic and (in audio_openai_realtime.py) the speaker open by default. This
# is the SAME "default" PCM robot_speech.speak()'s espeak call and the old PyAudio-based code's
# default device both already resolved to -- it chains through to PipeWire's default sink/source,
# so `wpctl set-default` still moves every audio path on the robot at once (see AUDIO_OUTPUT_DEVICE
# _NAME in config.py for how to pin the speaker path to something else).
ALSA_DEFAULT_DEVICE = "default"

REPO_ROOT = Path(__file__).resolve().parent
WAKEWORD_MODELS = build_wakeword_model_paths(REPO_ROOT)


class AlsaPcmStream:
    """Minimal PyAudio-Stream-compatible wrapper around one alsaaudio.PCM handle.

    Opening a PCM by name through `alsaaudio` calls ALSA's snd_pcm_open() directly on that one
    name -- unlike pyaudio.PyAudio(), which makes PortAudio's ALSA hostapi hint-enumerate and
    probe EVERY named PCM type in /usr/share/alsa/alsa.conf (surround51, iec958, jack, oss, ...)
    just to build a device-index table, which is what used to flood the service's startup log
    with ALSA/libjack errors on every boot for PCM types this robot doesn't have. Going straight
    to the ALSA API for the one device name we actually use ("default", see ALSA_DEFAULT_DEVICE)
    avoids that enumeration entirely rather than merely hiding its output.

    alsaaudio.PCM.read() always returns exactly one ALSA period (the periodsize the PCM was
    opened with) and takes no length argument, unlike pyaudio.Stream.read(n, ...). Every read call
    site in this codebase already asks for exactly one period's worth of frames (CheckForAudio
    Command and every mic read in audio_openai_realtime.py all read config.CHUNK frames), so this
    wrapper keeps those call sites' read(n, exception_on_overflow=...) signature unchanged rather
    than rewriting each of them for alsaaudio's API.
    """

    def __init__(self, pcm, periodsize, frame_bytes, error_cls):
        self._pcm = pcm
        self._periodsize = periodsize
        self._silence = bytes(frame_bytes)
        self._error_cls = error_cls

    def read(self, num_frames, exception_on_overflow=True):
        if num_frames != self._periodsize:
            raise ValueError(
                f"AlsaPcmStream opened with periodsize={self._periodsize}, asked to read "
                f"{num_frames} frames -- alsaaudio can't satisfy a different size per call"
            )
        try:
            length, data = self._pcm.read()
        except self._error_cls:
            if exception_on_overflow:
                raise
            return self._silence
        # Live-tested 2026-09-23 on robot2: a real capture overrun (3s stall) did not raise or
        # return a negative length -- pyalsaaudio 0.11 recovers the xrun internally and the next
        # read() just returns the next period normally. This branch is defensive belt-and-braces
        # for older/other alsa-lib behavior, not the observed path.
        if length < 0:
            if exception_on_overflow:
                raise self._error_cls(f"PCM read overrun (code {length})")
            return self._silence
        return data

    def write(self, data):
        self._pcm.write(data)

    def stop_stream(self):
        pass

    def close(self):
        self._pcm.close()


def initOpenWakeWord():
    logger.info("Init open wake word models")
    openwakeword.utils.download_models()
    owwModel = Model(wakeword_models=WAKEWORD_MODELS)
    logger.info("oww model keys = %s", owwModel.models.keys())
    return owwModel


def initMicrophone():
    # Deferred import (like requirements.txt documents for pyaudio, its predecessor here): not
    # installed on the hardware-free CI runner, so importing it here rather than at module level
    # keeps audio_pipeline importable -- and CheckForAudioCommand's logic testable -- without it.
    import alsaaudio

    logger.info("Init microphone")
    frame_bytes = CHUNK * CHANNELS * 2  # 2 bytes/sample for PCM_FORMAT_S16_LE
    pcm = alsaaudio.PCM(
        alsaaudio.PCM_CAPTURE,
        alsaaudio.PCM_NORMAL,
        channels=CHANNELS,
        rate=RATE,
        format=alsaaudio.PCM_FORMAT_S16_LE,
        periodsize=CHUNK,
        device=ALSA_DEFAULT_DEVICE,
    )
    return AlsaPcmStream(pcm, periodsize=CHUNK, frame_bytes=frame_bytes, error_cls=alsaaudio.ALSAAudioError)


def CheckForAudioCommand(
    mic_stream,
    owwModel,
    gate=None,
    muted_state=None,
    digit_wait_state=None,
    wake_detector=None,
    vad=None,
    listening=None,
):
    """`wake_detector` (wake_detector.WakeWordDetector) owns the "rowbow" decision across chunks;
    `vad` (wake_detector.RecentSpeechVad) gates rowbow only. A bare call with neither falls back to
    a stateless single-chunk test at WAKE_THRESHOLD, which is what the unit tests exercise."""
    result = 0
    try:
        rawaudio = mic_stream.read(CHUNK, exception_on_overflow=True)
    except Exception:
        logger.error("audio input overflow")
        return 0

    # The robot is speaking (or just finished). Keep DRAINING the mic -- dropping the read instead
    # would let PyAudio's buffer overflow and desynchronise the stream -- but do not score it, and
    # do not let it reach the model at all.
    #
    # This is the fix for the 2026-08-03 self-trigger: `robo list` speaks the command menu aloud and
    # openwakeword heard the robot say its own wake words, putting it into a roaming behaviour
    # unprompted at scores of 0.60-0.67. See robot_speech.py.
    #
    # Listening switched off (web mic button / `robo listen off`, robot_speech.ListeningFlag) takes
    # the same path: drain, score nothing, and reset the model when it comes back on.
    if (gate is not None and gate.muted()) or (listening is not None and not listening.enabled()):
        if muted_state is not None:
            muted_state["was_muted"] = True
        return 0

    audiobuff = np.frombuffer(rawaudio, dtype=np.int16)

    # First unmuted chunk after speaking: wipe the model's accumulated context. openwakeword scores
    # across a rolling window, so without this it would still be looking at the tail of the robot's
    # own utterance for several chunks after the gate opens.
    if muted_state is not None and muted_state.get("was_muted"):
        muted_state["was_muted"] = False
        owwModel.reset()
        if wake_detector is not None:
            wake_detector.reset()
        if vad is not None:
            vad.reset()
        return 0

    # The VAD runs on EVERY scored chunk, not only when rowbow scores, so its lookback window is
    # current when it is asked. It gates rowbow alone -- STOP and the command models never see it.
    speech = vad(audiobuff) if vad is not None else True
    prediction = owwModel.predict(audiobuff)

    # STOP dominates every action and cancels a pending tag number, including a digit
    # or expired goto window in this same chunk. Do this before other recognizers reset
    # the model or mutate command state. Parent-side cancellation is a separate contract.
    if prediction["stop"] >= 0.20:
        logger.info("stop prediction = %s", prediction["stop"])
        if digit_wait_state is not None:
            digit_wait_state["deadline"] = None
        owwModel.reset()
        return OWW_COMMAND_STOP

    # goto-digit window expired with no digit heard: fall back to the bare-GOTO refuse-cleanly
    # behavior (behaviors/goto.py speaks "No destination given"), same as if "go to" had been said
    # alone. Checked before the per-model blocks below so a real command that also fires in this
    # same chunk still overwrites `result`, matching every other model's last-write-wins pattern.
    if (
        digit_wait_state is not None
        and digit_wait_state.get("deadline") is not None
        and monotonic() > digit_wait_state["deadline"]
    ):
        logger.warning("goto: no tag number heard in time, falling back to a bare 'go to'")
        result = OWW_COMMAND_GOTO
        digit_wait_state["deadline"] = None

    mdl = "rowbow"
    if wake_detector is not None:
        fired = (
            wake_detector.update(prediction[mdl], speech=speech, vad_score=vad.recent_max if vad is not None else 0.0)
            is not None
        )
    else:
        fired = speech and prediction[mdl] >= _config.WAKE_THRESHOLD
    if fired:
        logger.info("got Mr Robo keyword!")
        logger.debug("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_ROBO
        owwModel.reset()

    mdl = "Sleep"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_SLEEP
        owwModel.reset()

    mdl = "Find_April_Tag"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_APRIL
        owwModel.reset()

    mdl = "Follow_Line"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_LINE
        owwModel.reset()

    mdl = "Scan"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_SCAN
        owwModel.reset()

    mdl = "Go_To"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        if digit_wait_state is not None:
            # Don't dispatch yet -- wait up to GOTO_DIGIT_WINDOW_SEC for a digit model ("one".."ten")
            # to supply the tag id (see the digit loop below). No digit in time falls back to the
            # bare-GOTO refusal via the timeout check above.
            #
            # 2026-09-19 (live-observed): owwModel.reset() a few lines down clears the SHARED audio
            # feature buffer every model reads from (openwakeword's AudioFeatures.reset() re-seeds
            # it with embeddings from 4s of synthetic noise, not silence). A tag number spoken with
            # no gap after "go to" lands on that noise before real audio flushes it out, so the
            # digit model scores low -- this is a real recognition gap, not a bug in the state
            # machine below (confirmed against real journalctl scores: same-session hits and misses
            # tracked directly to whether a ~1s pause happened). README.md's voice-commands section
            # documents this for the operator; nothing here currently papers over it.
            logger.info("goto: awaiting a tag number for %.1fs", GOTO_DIGIT_WINDOW_SEC)
            digit_wait_state["deadline"] = monotonic() + GOTO_DIGIT_WINDOW_SEC
        else:
            # No state to track across calls (e.g. a bare/unit-test call) -- match the old
            # immediate-dispatch behavior rather than silently swallowing "go to".
            result = OWW_COMMAND_GOTO
        owwModel.reset()

    # OWW_COMMAND_FACE was a stale repurposing of "one" per Documentation/plan-archive/OWW_TRAINING_PLAN.md Sec 3;
    # "one"-"four" were retrained fresh as pure digits for the goto-digit state machine below, and
    # face-follow now needs its own new trigger phrase (not yet chosen, not voice-reachable today).

    # Pilot models (Documentation/plan-archive/OWW_TRAINING_PLAN.md): trained on 20000 samples/125000 steps,
    # ~65-82% accuracy / ~40-65% recall on synthetic validation -- below the other models'
    # quality, kept at the same 0.50 threshold as most others pending live-testing feedback per
    # the plan's Phase 7.
    mdl = "map"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_MAP
        owwModel.reset()

    mdl = "explore"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_EXPLORE
        owwModel.reset()

    mdl = "list_commands"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_LIST_COMMANDS
        owwModel.reset()

    mdl = "relocalize"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_RELOCALIZE
        owwModel.reset()

    mdl = "escape"
    # Raised 0.50 -> 0.70, 2026-09-18 (operator directive): live-observed false-triggering on
    # ambient noise/quiet-room silence at the default 0.50 -- same class of over-sensitivity
    # already mitigated for "eight"/"ten" below. Now that OWW_COMMAND_ESCAPE also requires the
    # "robo" wakeword first (robotmain.py fix, same date), this raise is belt-and-suspenders, not
    # the only fix -- but a directly-dispatched physical maneuver still warrants a higher bar than
    # the 0.50 most other keywords use.
    if prediction[mdl] >= 0.70:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_ESCAPE
        owwModel.reset()

    mdl = "get_status"
    if prediction[mdl] >= 0.50:
        logger.info("%s prediction = %s", mdl, prediction[mdl])
        result = OWW_COMMAND_GET_STATUS
        owwModel.reset()

    # The digit models ("one".."ten") dispatch the goto-digit state machine's tag id ONLY while
    # awaiting one (Go_To fired within the last GOTO_DIGIT_WINDOW_SEC, see above); heard any other
    # time they are log-only.
    #
    # eight/ten bumped to 0.75 as an interim mitigation: both were observed live false-triggering
    # on ambient noise/silence at >=0.50 (matches their elevated synthetic-validation false-positive
    # rates, 0.97/hr and 2.04/hr vs mostly <1/hr for the rest). A retrain with higher
    # max_negative_weight is queued; drop this back to 0.50 once that lands and tests clean.
    log_only_thresholds = {"eight": 0.75, "ten": 0.75}
    digit_awaiting = (
        digit_wait_state is not None
        and digit_wait_state.get("deadline") is not None
        and monotonic() <= digit_wait_state["deadline"]
    )
    for mdl in VOICE_GOTO_DIGIT_WORDS:
        if prediction[mdl] < log_only_thresholds.get(mdl, 0.50):
            continue
        if digit_awaiting and mdl in VOICE_GOTO_DIGIT_WORDS and digit_wait_state is not None:
            tag_id = VOICE_GOTO_DIGIT_WORDS[mdl]
            logger.info("goto: tag number '%s' (%s) prediction = %s", mdl, tag_id, prediction[mdl])
            result = (OWW_COMMAND_GOTO, (tag_id,))
            digit_wait_state["deadline"] = None
        else:
            logger.debug("[log-only] %s prediction = %s", mdl, prediction[mdl])
        owwModel.reset()

    sleep(0.01)
    return result


def audioThread(queue, gate=None, listening=None):
    loops = 0
    muted_state = {"was_muted": False}
    digit_wait_state = {"deadline": None}

    while True:
        try:
            mic_stream = initMicrophone()
            owwModel = initOpenWakeWord()
            wake_detector = WakeWordDetector.from_config(_config)
            vad = make_vad(_config)
            logger.info("audio thread initialized")
            break
        except Exception as e:
            logger.warning("audio init failed, retrying in 5s err=%s", e)
            sleep(5)

    while True:
        try:
            loops = loops + 1
            result = CheckForAudioCommand(
                mic_stream,
                owwModel,
                gate=gate,
                muted_state=muted_state,
                digit_wait_state=digit_wait_state,
                wake_detector=wake_detector,
                vad=vad,
                listening=listening,
            )
            if (result != 0):
                logger.info("push audio result into queue %s", result)
                queue.put(result)
        except Exception as e:
            logger.warning("audio loop error, reinitializing stream err=%s", e)
            try:
                mic_stream.stop_stream()
                mic_stream.close()
            except Exception:
                pass
            sleep(1)
            while True:
                try:
                    mic_stream = initMicrophone()
                    logger.info("audio stream reinitialized")
                    break
                except Exception as e2:
                    logger.warning("audio reinit failed, retrying in 5s err=%s", e2)
                    sleep(5)
