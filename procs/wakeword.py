# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Wake-word listening, in its own process.

WHY THIS IS STAGE 1
-------------------
openwakeword runs continuous TFLite inference in a C extension that does not release the GIL. It was
measured as the single largest source of sensor-sampling jitter in this robot -- turning it OFF took
IMU gaps >=20 ms from 1324 to 3 per 3 min, and the IMU from 93.1 to 98.4 Hz (config.py has the full
A/B). Voice control has been disabled since 2026-08-02 purely to protect sampling.

That trade is only necessary while the listener shares a GIL with the sensor threads. In its own
process it competes for a CORE, not for the interpreter lock, and this machine has four.

So this stage is the one with a feature win attached: it is the difference between "voice control is
off so SLAM can have clean odometry" and having both.

THE BOUNDARY WAS ALREADY THERE
------------------------------
`audio_pipeline.audioThread(queue)` shares exactly one thing with the rest of the robot: it calls
`queue.put(<int command id>)`. No locks, no shared objects, no hardware other than the mic it opens
itself. That is why this is the cheapest cut available and why it goes first -- the code below is
almost entirely lifecycle, not logic.

A NOTE ON WHAT COMES BACK WITH VOICE
------------------------------------
One endurance run ended 43 s in on a voice `stop`, and that was written up as the mic false-
triggering on the robot's own motor noise. Worth knowing, but the attribution was inferred from a
single event rather than measured, and the operator has run this for years without a recurrence --
so it is not a reason to keep voice off. See config.py and README §9 for what is actually known.
"""

from __future__ import annotations

from robot_logging import get_logger

logger = get_logger("procs/wakeword")


def wakeword_main(out_queue, speech_gate_value=None, listening_value=None) -> None:
    """Child entry point. Runs the existing listener loop, writing to a multiprocessing queue.

    Deliberately reuses `audio_pipeline.audioThread` unchanged rather than reimplementing it: that
    function already handles mic init retry, stream reinit after an overflow, and model loading, all
    of which were tuned against real hardware failures. A queue is a queue -- it does not care which
    kind it is -- so the only thing that changed is which side of a process boundary it runs on.

    The heavy imports (alsaaudio, openwakeword, tflite_runtime, numpy) happen HERE, inside the child.
    Under spawn the parent never loads them at all, so the parent's interpreter stays smaller and
    TFLite is not even resident in the process that owns the sensor threads.
    """
    from audio_pipeline import audioThread
    from robot_speech import ListeningFlag, SpeechGate

    # The gate is a shared monotonic deadline, not a flag -- see robot_speech.py. A module-level
    # boolean in the parent could not reach this process at all, which is precisely why the
    # self-trigger fix had to be designed around the process boundary rather than bolted onto it.
    gate = SpeechGate(shared=speech_gate_value) if speech_gate_value is not None else None
    if gate is None:
        logger.warning("no speech gate supplied -- the robot can trigger its OWN wake words")

    listening = ListeningFlag(shared=listening_value) if listening_value is not None else None

    logger.info("wake-word listener starting in its own process")
    audioThread(out_queue, gate=gate, listening=listening)


def bridge_into(get_queue, local_queue, stop_event=None) -> None:
    """Drain the cross-process queue into robotmain's in-process command queue.

    `get_queue` is a CALLABLE, not a queue, so the bridge follows the child across a restart. The
    supervisor hands each replacement a brand-new queue -- a child killed while its feeder thread
    held the queue's write lock would otherwise deadlock the replacement, the same failure that was
    found and fixed for the mapping child on 2026-08-03.

    Runs as a thread in the PARENT. It exists so that nothing downstream of `audioQueue` has to
    change: robotmain's drain loop, the FIFO injector that shares the same queue, and the command
    dispatch all keep working exactly as before.

    Cost is one thread that is blocked in `mp_queue.get()` essentially all the time. A blocking get
    releases the GIL, so this thread is not a hog -- it is the cheap half of the trade that moves
    TFLite out.
    """
    while stop_event is None or not stop_event.is_set():
        try:
            item = get_queue().get(timeout=1.0)
        except Exception:
            # queue.Empty on timeout is the normal path; anything else (a closed queue during
            # shutdown) should also just end the loop rather than spam the journal.
            if stop_event is not None and stop_event.is_set():
                return
            continue
        if item is None:
            return
        try:
            local_queue.put(item)
        except Exception:
            logger.warning("failed to forward wake-word command %s", item, exc_info=True)
