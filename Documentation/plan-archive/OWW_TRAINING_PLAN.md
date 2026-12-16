# openWakeWord Custom Model Training — expanding the voice command set

**Status: COMPLETE, merged to main (2026-09-17).** All 16 models this plan called for (7 new
phrase models + digits `five`–`ten`, plus `one`–`four` retrained) were trained on a development laptop
and are live in `owwmodels/`, each ~206,764 bytes — matching the export-size sanity check in §2.

Of the two categories of integration work in §3/§4: the five straightforward commands (`map`,
`explore`, `list commands`, `relocalize`, `escape`) are fully wired into `audio_pipeline.py`
dispatch and hardware-validated. The two commands that needed real code design —
**`get status` and `goto tag <N>`'s digit state machine — were NOT built**; their models detect and
log, but nothing dispatches yet. That remaining work is tracked in `Documentation/TODO.md` under "Voice: `get
status` behavior + goto-digit state machine" rather than in this plan, since it's now an
implementation task rather than a training-pipeline one.

The rest of this document is the original plan, kept as-written for reference.

---

## 1. Goal

Add voice-triggerable wake-word models for seven more `robo` commands, on top of the eight
per-phrase models already live (`rowbow`, `Sleep`, `Find_April_Tag`, `Follow_Line`, `stop`, `Scan`,
`Go_To`, `one`):

- `map`
- `explore`
- `list commands`
- `relocalize`
- `escape`
- `get status`
- `goto tag <N>` — needs recognizing spoken numbers **one through ten** as the tag id, not just the
  bare trigger phrase.

This is a training-pipeline task first (produce new `.tflite` files) and an integration task second
(wire each new model into the existing per-model dispatch code). The two are tracked separately
below because two of the seven commands need real code design, not just a trained model.

---

## 2. How the existing pipeline actually works (verified against the live repo, 2026-09-14)

**The eight existing custom models in `owwmodels/` are all 206,748 bytes** — `rowbow.tflite`,
`Sleep.tflite`, `Find_April_Tag.tflite`, `Follow_Line.tflite`, `stop.tflite`, `Scan.tflite`,
`Go_To.tflite`, `one.tflite`/`two.tflite`/`three.tflite`/`four.tflite`, `living_room.tflite` — a
fixed size distinct from the larger stock community models formerly present (`hey_jarvis.tflite`
1.28MB, `hey_mycroft.tflite` 860KB, `timer.tflite` 1.74MB, `weather.tflite` 1.15MB). That fixed size
is what openWakeWord's own training pipeline exports, and it's a useful sanity check after training
a new model: if the export isn't ~207KB, something in the pipeline diverged from the proven setup.

**Voice detection does NOT go through the generic FIFO command parser** (`test_injector.py`'s
`COMMAND_NAME_MAP`) that `robo <cmd>` and the web UI use. `audio_pipeline.py` instead has a
**hardcoded if-block per model name**, e.g.:

```python
mdl = "Go_To"
if prediction[mdl] >= 0.50:
    result = OWW_COMMAND_GOTO
...
queue.put(result)
```

Each detection produces exactly one fixed command id with **no arguments** — there is no path today
for a voice detection to carry a value the way `robo goto 3` or `robo spin -45` do over the CLI/FIFO
path (`test_injector.py`'s `_parse_goto_command`/`MOTION_COMMAND_MAP` handle arguments, but nothing
in `audio_pipeline.py` constructs the `(id, (value,))` tuple those expect).

`voice_command_catalog.py` is the registry: `VOICE_WAKEWORD_MODELS` (model file list) and
`VOICE_COMMAND_SPEECH` (their spoken-phrase display text) must stay positionally aligned;
`build_wakeword_model_paths()` turns the model list into `owwmodels/<name>.tflite` paths.

---

## 3. Per-command status (what training alone will and won't solve)

| Phrase | FIFO token exists (`test_injector.py`) | `audio_pipeline.py` dispatch block exists | Extra work beyond training |
|---|---|---|---|
| `map` | yes (`MAP`) | no | add one if-block, mirroring existing ones |
| `explore` | yes (`EXPLORE`) | no | add one if-block |
| `list commands` | yes (`LIST_COMMANDS`) | no | add one if-block |
| `relocalize` | yes (`RELOCALIZE`) | no | add one if-block |
| `escape` | yes (`ESCAPE`) | no | add one if-block |
| `goto tag <N>` | yes, but only bare `GOTO` (no arg) is currently reachable from voice | partial — `Go_To` block exists, sends no tag id; `behaviors/goto.py` refuses cleanly with no destination | **real code design** (see §4) |
| `get status` | **no FIFO token at all** — `robo get-status` is a pure HTTP wrapper around the `/imu` web endpoint (`stream_server.py`), it never goes through `test_injector`/`robotmain` | no | **real code design** (see §4) |

**Digits:** `one`–`four` already exist as trained models but are NOT currently used for numbers —
`one` fires `OWW_COMMAND_FACE` (an unrelated repurposing, presumably a leftover from before the
digit models had a real job). Need **new models for `five` through `ten`**, and a decision on
`one`–`four`: either retrain them fresh for the goto-digit role (reclaiming `one` from
`OWW_COMMAND_FACE`, which needs its own resolution — pick an alternate trigger for face-follow, or
accept it moves elsewhere) or pick different digit phrasing to avoid the collision. **Open decision,
not yet made — confirm the training configuration before reusing `one`.**

---

## 4. Code design needed before two of these commands can work by voice at all

**`goto tag <N>`** — needs a small state machine in `audio_pipeline.py`, not just a trained model:
1. `Go_To` detection enters an "awaiting tag number" state with a short timeout (a few seconds).
2. The next digit model (`one`…`ten`) that fires within that window supplies the id.
3. Dispatch as `(OWW_COMMAND_GOTO, (n,))` — the same tuple-with-argument pattern `SPIN`/`DRIVE`
   already use over the FIFO path, just constructed here instead of parsed from text.
4. Timeout with no digit heard: drop back to idle, same as `behaviors/goto.py`'s existing
   refuse-cleanly-with-no-destination behavior for a bare `GOTO`.

**`get status`** — needs a genuine new command end-to-end, since none of the FIFO/dispatch/behavior
layers currently exist for it at all:
1. New `OWW_COMMAND_GET_STATUS` constant in `config.py`.
2. A `robotmain.py` dispatch branch.
3. An actual behavior — almost certainly: read the same battery/tilt/heading data `/imu` already
   serves, and speak it via `robot_speech` (there is no existing "robot talks about its own status"
   behavior to reuse; `/imu`'s consumer today is `robo get-status`'s HTTP GET, not speech).

Both of these are worth a short focused design/implementation pass on their own, separate from the
model-training work below — flagging here so training work doesn't stall waiting on them, and so
they don't get treated as "just wire up the model" by mistake later.

---

## 5. Training pipeline (run on the Dell laptop)

**Phase 0 — Finalize keyword list.** 7 new phrase models (`map`, `explore`, `list_commands`,
`relocalize`, `escape`, `get_status`, and whatever `Go_To` needs if its phrase changes) + digits
`five`…`ten` (6 more, or reconfirm `one`–`four`'s fate first) = up to 13 new `.tflite` files.

**Phase 1 — Training environment.** Python 3.10 recommended (openWakeWord's training pipeline is
version-sensitive on `torch`/`tensorflow`). If the Dell laptop has an NVIDIA GPU, install a matching
CUDA `torch` build first — training is much faster with it; CPU-only still works. `git clone
https://github.com/dscripka/openWakeWord` and install its training extras per its current
`docs/training_models.md` (check the live repo for the exact install command — this has drifted
between releases; do not assume a command from an earlier session is still correct).

**Phase 2 — Synthetic positive samples.** Use openWakeWord's Piper-TTS-based sample generator to
synthesize each target phrase across many synthetic voices/speeds/pitches (thousands of clips per
phrase). No real microphone recordings needed — same approach that produced the eight existing
custom models.

**Phase 3 — Negative/augmentation data.** Pull the negative-speech and room-impulse-response/noise
datasets the training pipeline references, so each classifier learns to reject similar-sounding
speech and real-room noise, not just silence. This matters more for short/common-sounding phrases
(`map`, `escape`) than long distinctive ones.

**Phase 4 — Train.** Run the provided training script/notebook per phrase. Watch validation
false-accept/false-reject rates, not just accuracy — false-accept rate in a noisy room is what
actually matters for a robot that's always listening.

**Phase 5 — Export & sanity-check.** Confirm each exported `.tflite` is ~206,748 bytes (matches the
proven existing models — a quick check that export used the same architecture/pipeline as before).
Run each locally against a handful of laptop-mic test clips before shipping anywhere.

---

## 6. Bringing new models back to robot1

- Copy new `.tflite` files into `owwmodels/` (`scp`/`ssh` — no sshfs mount any more, see
  `AGENTS.md`'s Dev workflow section).
- Add each to `VOICE_WAKEWORD_MODELS` / `VOICE_COMMAND_SPEECH` in `voice_command_catalog.py`,
  keeping the two lists positionally aligned.
- Add the matching if-block per simple command in `audio_pipeline.py` (§3's five straightforward
  ones).
- Implement the `goto`-digit state machine and the new `get status` command+behavior (§4) — these
  need code review/design attention, not just model wiring.

---

## 7. Live validation

Restart `robot.service`, confirm `journalctl` shows `oww model keys` listing every new model name,
then say each phrase repeatedly in the actual room robot1 operates in and watch for both missed
triggers and false accepts (especially the short/common phrases) before calling any of them done.
Test `goto tag <N>` against multiple real tag ids, not just one, since the state-machine timeout and
digit-recognition accuracy are both new failure surfaces.

---

## 8. Commit

Branch → commit (new model binaries + `voice_command_catalog.py` + `audio_pipeline.py` changes,
plus `config.py`/`robotmain.py` for `get status`) → the usual ssh-based git flow (`AGENTS.md`),
static analysis and the full test suite at commit time only, per
`feedback_static_analysis_timing`.

Release cleanup: removed unused `hey_jarvis`, `hey_mycroft`, `living_room`, `timer`, and
`weather` classifiers. All models referenced by `VOICE_WAKEWORD_MODELS` remain.
