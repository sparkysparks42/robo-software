# Coral Plan: Edge TPU person detection and face finding

Status (updated 2026-10-16): **COMPLETE, archived to `Documentation/plan-archive/` 2026-10-16.** Merged to `main` (958fcd5..5b99c3c,
CI green) and running live on robot1. Every deploy step is done, and person detection, hybrid face finding,
follow-face and security mode are all live-tested; security was operator-confirmed. Regression tests:
`test/test_coral.py` (21) and `test/test_follow_face.py` (+3). The two follow-ups, moving face recognition onto
the Coral (done) and co-compiling the models (tried, not adopted), are in `Documentation/plan-archive/CORAL_FACE_RECOG.md`.
Hardware reference: `hardware/HARDWARE.md` §9.

Goal: when a Coral USB Accelerator is plugged in, `robot.service` runs the person/object detector on it by default.
Without one it runs on the CPU exactly as before. Pulling the Coral out mid-run costs about 20 s of vision, then
detection carries on on the CPU.

## Measurements (2026-10-16, SSD MobileNet v2 COCO, one 300x300 frame, median)

| Machine | CPU, 1 thread (how robo runs it) | CPU, best case | Coral, USB 3 | Coral, USB 2 |
|---|---|---|---|---|
| robot3 (Pi 4, 1 GB) | 155 ms | 53 ms (3 threads, ai-edge-litert) | **13.4 ms** | |
| robot2 (Pi 5) | 74 ms | 22.6 ms (4 threads) | **11.1 ms** | 31.5 ms |

- robot1's August in-robot measurement was 183 ms per frame. So the expected gain there is about 12-14x, and the
  CPU time goes back to everything else robot1 runs.
- Detections matched across every run (the person scored 0.77-0.79).
- Loading the model onto the Coral takes 2.6-4 s, once, at vision-process start. The first inference takes 30-40 ms.
- Pi 4 reserves core 3 for the I2C thread (`isolcpus=3`). Never ask TFLite for more threads than usable cores:
  4 threads on robot3 took 279 ms.
- Pi 5's 16K-page kernel works with the USB Coral. The driver library's layout is 64K-aligned (checked with
  `readelf`), and it ran.

## Design (what the branch changes)

- **`vision/persondetect.py`** picks a backend in `init()`:
  - `PERSON_DETECT_ACCEL = "CPU"`, or no Coral found on USB, means CPU. The check reads
    `/sys/bus/usb/devices`, `1a6e:089a` before firmware or `18d1:9302` after.
  - Otherwise it loads `models/mobilenet_ssd_v2_coco_quant_postprocess_edgetpu.tflite` through the
    `libedgetpu.so.1` delegate.
  - Any failure (no driver, device busy in another process, USB error) logs a warning naming the reason and
    uses the CPU model.
  - One INFO line records the result: `person detector: backend=<coral|cpu> (<reason>) init=<ms>`.
- **Unplugging the Coral mid-inference aborts the process.** It doesn't raise, so no Python code gets a chance
  to fall back. libedgetpu logs `F driver/usb/usb_driver.cc:857] transfer on tag 1 failed. Abort. ... USB transfer
  error 5` and calls `abort()` (tested 2026-10-16).
  - In `robot.service`, the supervisor restarts the vision process after 2 s (at most 5 restarts in 300 s). The
    replacement finds no Coral and starts on the CPU, so there is about 20 s with no vision.
  - Coral errors that do raise during `invoke()` are still caught: the code logs an ERROR, rebuilds the CPU
    interpreter, re-runs the frame, and stays on the CPU.
  - Avoiding the abort would mean patching libedgetpu (open source) or running the Coral in its own process.
    Not done.
- **Only `ai_edge_litert` gets the Coral.** With only `tflite_runtime` installed it runs on the CPU, because the
  driver is built for TF 2.19.1 and could crash tflite-runtime 2.14.
- **TFLite import is deferred into `init()`** and prefers `ai_edge_litert`, then `tflite_runtime`, then
  `tensorflow`. The module now imports without any TFLite installed, so tests can cover it.
- **`robotmain.py`** no longer calls `init_security_mode()` when the vision process is running. The parent never
  detects in that case, and only one process can hold the Coral. The legacy in-process path (`PROC_VISION_PROCESS=0`)
  still initializes as before.
- **`config.py`:** `PERSON_DETECT_ACCEL` = `AUTO` (default) or `CPU`. It can be overridden in `config_local.py` or
  with the env var `PERSON_DETECT_ACCEL` for one run (A/B without editing files).
- **`models/`:** adds the Edge TPU build, 6.9 MB, from Google's canned_models. It scores identically to the CPU model.
- **`tools/persondetect_check.py`:** runs the real `persondetect` module (same backend selection) on one image
  file and prints the backend, timing and detections. It refuses to run while `robot.service` is active.
- **Docs:** `Documentation/SETUP.md` (install), this plan, `README.md`, and one line in `AGENTS.md`.

Unchanged: the model, thresholds, pre/post-processing, the output format, and the CPU path's thread count. The
wake-word process keeps `tflite-runtime` 2.14.

## Deploy on robot1 (each step needs approval)

1. **Power check first.** The Coral shares the Pi 4's 1.2 A USB budget with the speaker.
   - On 2026-10-16 robot1 hard-reset around when the Coral was plugged in live, then logged two under-voltage
     events after boot. A clean reboot afterwards showed none.
   - Watch `vcgencmd get_throttled` during step 5. A later live plug-in (13:39) was clean.
2. **Back up robotenv, then install the driver and runtime** (`Documentation/SETUP.md`, Coral section):
   - With `robot.service` stopped, run `cp -a ~/robot/robotenv ~/robot/robot-venv-backup-10-16-2026`. The backup is
     never used or edited. robotenv itself gets the changes. Restoring the backup puts it back at its original path,
     so its hardcoded paths (the `bin/` script shebangs) are right again.
   - `sudo apt-get install` the `libedgetpu1-std` .deb.
   - `pip install -c numpy<2 ai-edge-litert==2.0.2` into robotenv. robotenv must stay on numpy 1.26.4.
     ai-edge-litert on numpy 1.26.4 has been checked on the CPU only (robot3); the Coral path on 1.26.4 gets
     checked here.
   - Re-plug the Coral or reboot so the udev rule applies.
3. **Check the wake-word process still works.** It imports `tflite_runtime`, which this step doesn't touch. Confirm
   a wake word still triggers after the restart.
4. **Check out the branch on robot1 and restart** (`./tools/restart_and_audit.sh 120 45`).
   - Expect `backend=coral (Coral detected)` from the vision process.
   - Confirm `lsusb -t` shows the Coral at 5000M.
5. **Live checks.** Nothing here moves the robot except where marked.
   - **Detection check, no motion.** Save `GET :8080/snapshot.jpg` with a person in view, stop the service, then run
     `tools/persondetect_check.py` on the frame. Run it again with `PERSON_DETECT_ACCEL=CPU` and compare: the
     backend, the timing, and the same person found by both.
   - **In-service timing.** Halloween mode runs the person detector on every frame while it waits parked. Start
     `robo halloween` with **nobody in view** and watch the vision telemetry's `person(dur=...)`: about 15 ms on
     the Coral vs about 180 ms on the CPU. Then `robo stop`. Halloween roams as soon as it sees a person, so keep
     people out of view or run it in the pen.
   - **Power under load.** During the halloween run, make robo speak (a wake word or a spoken command) and watch
     `vcgencmd get_throttled`. Stop at the first under-voltage.
   - **A/B:** `systemctl --user set-environment PERSON_DETECT_ACCEL=CPU`, restart, expect `backend=cpu`. Then
     `unset-environment` and restart again.
   - **Fallback, done 2026-10-16 with the check tool (service stopped, no motion):** unplugging mid-loop aborted
     the process (see Design). With the Coral still unplugged, the service started on `backend=cpu (no Coral on
     USB)`.
     - Supervisor recovery, confirmed: after the Coral was plugged back in, `kill -ABRT` on the vision child (the
       same signal libedgetpu's abort raises) logged `child 'vision' was killed by signal 6`. The supervisor
       restarted it once, and the new child came back with `backend=coral`.
     - Plugging the Coral in live with robot.service running caused no reset and no under-voltage (13:39). So
       robot1's 12:21 hard reset is not shown to be a hot-plug problem.
   - **Results 2026-10-16:**
     - Check tool on the test photo: Coral 20.0 ms vs CPU 146 ms.
     - Real camera frame with a person: Coral 16.4 ms vs CPU 147 ms; person 0.93 on both.
     - In-service halloween parked: `person(dur=19-23 ms)`.
     - Coral flat out (17 ms) plus the ghost sound at full volume: `throttled=0x0`.
     - A/B with `PERSON_DETECT_ACCEL=CPU` worked.
     - Wake word confirmed by the operator.
     - The USB speaker dropped off the bus twice during a WAKEUP acknowledgment, with no Pi under-voltage. This is
       pre-existing (it happened on `main` Oct 14-15 without the Coral) and not attributed to the Coral.
6. **After live validation**, add the regression tests below. Then merge to `main` (`--ff-only`) from the dev box,
   push, and watch CI. Done 2026-10-16.

**Rollback, lightest first:**
1. **Back to the CPU, keeping everything installed:** set `PERSON_DETECT_ACCEL=CPU` (env var or `config_local.py`),
   or unplug the Coral.
2. **Restore the venv:**
   ```
   systemctl --user stop robot.service
   mv ~/robot/robotenv ~/robot/robotenv-coral-failed
   mv ~/robot/robot-venv-backup-10-16-2026 ~/robot/robotenv
   systemctl --user start robot.service
   ```
   This is safe even while still on this branch. Without `ai-edge-litert` the code never loads the Coral driver
   and runs on the CPU (the Coral is used only through ai-edge-litert; loading the driver into tflite-runtime 2.14
   could crash).
3. **Back out the code:** `git checkout main` on robot1, then restart.
4. **Remove the driver:** `sudo apt-get remove libedgetpu1-std`. It's harmless left installed: nothing loads it
   without this branch and ai-edge-litert.

## Regression tests (`test/test_coral.py`, written after live validation)

- `coral_present()` against a fake sysfs tree: pre- and post-firmware IDs, other devices only, unreadable entries.
- `init()` picks a backend, using fake `Interpreter`/`load_delegate`:
  - CPU when forced to `CPU`.
  - CPU when no Coral is found.
  - Coral when the delegate loads.
  - CPU with a warning when the delegate raises or the Edge TPU model is missing.
- A Coral `invoke()` that raises (not the unplug abort) switches to the CPU, still returns that frame's detections,
  and doesn't retry the Coral.
- `robotmain` skips `init_security_mode()` when the vision process is up (not covered: no lightweight seam into
  robotmain).
- `SsdDetector` reads outputs by name with a scrambled positional order, and ignores entries past `count`.
- Face finding:
  - `_tile_origins` layout (640x480 -> 3x3; tile larger than frame -> one).
  - Tile-to-frame coordinate mapping.
  - Duplicate merging (IoU and containment).
  - Backends: `CPU` -> HOG; no Coral -> HOG; Coral raising -> HOG for that frame and after; tflite-runtime-only
    venv -> person CPU and face HOG with no delegate loaded.
  - A frame-edge face comes back "Unknown" without dlib on the Coral, and is recognized as before on HOG.
  - A half face at an inner tile edge is dropped even when it outscores the whole face.
- Follow-face's freshness gate (`test/test_follow_face.py`): one steer per result, frames captured before the move
  ended are ignored, and proximity safety runs on the waiting loops.

## Hybrid face detection (added 2026-10-16, deployed on robot1)

The Coral *finds* faces and dlib still *recognizes* them, against the existing `encodings.pickle` (person_b, person_a,
person_c, person_d). No re-enrolling is needed. Moving recognition onto the Coral too is a separate Documentation/TODO.md item.

**Design:**
- `vision/facedetect.py` uses Google's SSD MobileNet v2 face model
  (`models/ssd_mobilenet_v2_face_quant_postprocess_edgetpu.tflite`, 6.7 MB, from google-coral/test_data).
- `FACE_DETECT_ACCEL` = `AUTO` (Coral when present) or `CPU`. `CPU`, or no Coral, keeps today's dlib HOG exactly.
- **Tiles.** The model sees 320x320, where a ~50 px face in a 640x480 frame is too small: it scored 0.31 on the full
  frame and 0.92 in a 320x240 tile. Each check runs the full frame (for close faces) plus a 3x3 grid of 320x240 tiles
  at half-tile stride, 10 Coral runs in all.
- **Merging duplicates.** Overlapping tiles report the same face more than once. A box is dropped if it overlaps a
  higher-scoring one (IoU > 0.3) or lies at least 60% inside it (a face clipped at a tile edge).
  `FACE_DETECT_MIN_SCORE` = 0.5.
- Shared Coral plumbing lives in `vision/edgetpu.py`, used by both detectors.
  - SSD outputs are read **by name and only up to `count`**. During the feasibility test, positional reads past
    `count` returned stale boxes from earlier runs.
- One process can run both models on the Coral. They take turns: each switch re-sends the model weights, about
  20 ms on robot1 (each slower than alone: person 16 -> 37 ms, face 11 -> 31 ms).

**Measured on robot1, 2026-10-16** (operator's face, real 640x480 camera frame, real module, service stopped):

| | Coral (AUTO) | dlib HOG (CPU) |
|---|---|---|
| Finding faces | 111 ms | 557 ms |
| Finding + recognizing | 627 ms -> "person_a" | 1010 ms -> "person_a" |
| Security's heaviest loop (person + face finding) | 171 ms | 574 ms |

- dlib recognition (~450-520 ms per face found) is now the dominant cost.
- In service, the vision process logs `face detector: backend=coral (Coral detected)`.
- **Live follow-face runs (2026-10-16) found three problems, all fixed:**
  1. **Half faces at the frame edge.** The Coral model finds half faces that HOG never did, and dlib's fingerprint
     of half a face is unreliable: person_a's face cut off at the right edge matched "person_d" at 0.60. On the Coral path, a
     box within `FACE_EDGE_MARGIN_PX` (2 px) of the frame edge is now reported as "Unknown" without running dlib.
  2. **Half faces at an inner tile edge.** person_a's face cut off at the y=360 seam of the middle tile row came back as
     "person_b" (0.56), and could outscore the whole face when duplicates were merged. Tile detections touching an inner
     tile edge are now dropped. Tiles overlap by half, so a face up to half a tile appears whole elsewhere, and
     bigger ones come from the full-frame pass.
  3. **Follow-face re-acting on old results** (predates the Coral work). It logged 53 "found my friend" from 8
     results, and 44 turns stacked past the face. It now steers only on a result whose frame was captured after the
     last steering move finished (`latest_meta_ts()`, like apriltag search). Proximity safety still runs on the
     loops that wait.
- **After the fixes:** all 9 recognized faces were "person_a" (distance 0.35-0.43), with 5 steering decisions and no
  under-voltage.
  - Whole faces often scored right at `FACE_DETECT_MIN_SCORE` (0.50-0.69). If follow-face seems slow to lock on, try
    0.4, with data first.
  - Pre-existing, not changed: follow-face's "drive forward" (`robotTravel(12)`) is a continuous drive until the
    next decision or the safety sensors stop it, not 12 inches.
- **Security mode, live, 2026-10-16 (operator-run, 15:06-15:08, robot1 on `main`):** worked, and the operator
  confirmed it.
  - Vision telemetry: `face(dur=190-206 ms)` (finding + recognition) and `person(dur=52-61 ms)`. The two models trade
    places on the Coral every frame.
  - The vision frame rate with both detectors running was 3.4-4.5 fps, vs ~1.1 fps all-detectors-on-CPU in August.
  - Two person alerts were saved (0.58, 0.50). No vision errors, `throttled=0x0`.

## Later (not in this branch)

- **Custom-face recognition on the Coral** (Documentation/TODO.md). dlib recognition costs ~450 ms per face. Replacing it needs a
  face-embedding model quantized and compiled with `edgetpu_compiler` (x86-only, also discontinued, still runs), and
  re-enrolling the faces with it.
- **CPU path thread count.** It is not set today (the default measured as 1 thread). A setting capped at usable
  cores would speed up robots without a Coral, but it costs cores that other processes need.
- **Other robots.** robot2 and robot3 have test environments at `~/coral-env` (benchmark script `bench.py`). They can be
  deleted, or used to repeat the measurements.
