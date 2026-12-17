# Robo Software

<p align="center"><img src="images/robo.jpg" alt="The Robo tracked robot" width="360"></p>

Robo controls a tracked mobile robot with voice commands, camera perception, mapping, AprilTag
navigation, and GPIO motor control. Python runs the behaviors and navigation; the C++ `robosense`
daemon handles sensor acquisition, the servo controller, and camera capture by default.

**Tested and supported hardware: Raspberry Pi 4 and Raspberry Pi 5 with at least 4 GB RAM.**
Other Raspberry Pi models, boards with less than 4 GB RAM, and other single-board computers are
not tested. 2G Ram may work, but 1G has been flaky.  
The installation documented here uses 64-bit Raspberry Pi OS based on
Debian 12 (Bookworm), Python 3.11, and a C++20 toolchain.

A supported Pi is only part of the robot: the attached devices, wiring, GPIO assignments, power
supply, and calibration must also match the selected configuration.

## Setting up a new robot

Start with [Documentation/SETUP.md](Documentation/SETUP.md). It covers OS packages, the Python
virtual environment, ALSA/PipeWire audio, real-time scheduling permissions, the native daemon build,
service installation, and optional telemetry and notifications.

Configure both parts of the system:

- Everything private to one robot lives in the repo's gitignored `local/` folder (Documentation/SETUP.md step 9):
  `local/config_local.py` overrides `config.py`'s Python defaults, `local/robosense.toml` holds the native
  daemon's settings, and `local/robot.env` the service environment and secrets.
  [robot-configs/](robot-configs/README.md) contains Pi 4 and Pi 5 examples.
- Start `local/robosense.toml` from the appropriate profile in `robosense/config/`, then check its wiring, sensor
  settings, and calibration for your robot. Python sensor constants do not override the daemon's TOML settings.

The robosense daemon is the sole sensor and camera acquisition backend. Both the Pi 4 and
Pi 5 reference installations use it. Native startup, sensor streams, and camera capture
have been checked on the Pi 4.

The included detector weights are permissively licensed: Google's SSD person and face models and the
YOLOX-Tiny person model (Apache 2.0), and the YuNet face model (MIT). The optional InsightFace-derived Coral
recognizer is omitted from public exports; recognition falls back to CPU/dlib when absent.
See [models/README.md](models/README.md).

Face enrollment is optional. Without valid local enrollment, faces are detected and labeled
`Unknown`. See [Documentation/FACE_ENROLLMENT.md](Documentation/FACE_ENROLLMENT.md) for private
storage, enrollment, and migration. Follow-face needs no enrollment: it locks onto the first face
it sees and follows only that face, by its Coral embedding.

## Hardware designs

Mechanical CAD, electrical CAD, and manufacturing exports are maintained in the separate
**`robo-hardware`** repository. This `robo-software` repository contains the runtime code and
hardware integration/wiring documentation. Clone the repositories as siblings when working on both.

## Licensing

Original software is [MIT](LICENSE), with attribution to mike costa <mike@mike-costa.com>.
Sound clips are [CC BY 4.0](sounds/LICENSE.md). Photos in `images/` are CC BY 4.0, with the
same attribution. Bundled third-party material retains its own
terms; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). CAD is in `robo-hardware` under CC BY 4.0.

## Other documents

- [hardware/HARDWARE.md](hardware/HARDWARE.md): component inventory, wiring, GPIO assignments, and boot settings. Parts to buy: `robo-hardware` `BOM.md`.
- [hardware/custom-hat-pcb.md](hardware/custom-hat-pcb.md): custom motor/output PCB, software view (the board design is in `robo-hardware`).
- [hardware/HEAD_CALIBRATION.md](hardware/HEAD_CALIBRATION.md): camera and pan/tilt geometry calibration.
- [robosense/README.md](robosense/README.md): native daemon build, configuration, shared memory, and command API.
- [Documentation/WEB_API.md](Documentation/WEB_API.md): web controls and HTTP endpoints.
- [Documentation/IMU_HEADING.md](Documentation/IMU_HEADING.md): heading estimation.
- [Documentation/DOCKING.md](Documentation/DOCKING.md): the dock, the docking routine, and its calibration.
- [Documentation/OPTICAL_FLOW_PLAN.md](Documentation/OPTICAL_FLOW_PLAN.md): the optional PMW3901 optical flow sensor:
  wiring, switches, mounting, calibration.
- [Documentation/pi-comparison.md](Documentation/pi-comparison.md): recorded Pi 4/Pi 5 performance comparisons.
- [Documentation/TODO.md](Documentation/TODO.md): open work and validation gaps.
- [owwmodels/TRAINING.md](owwmodels/TRAINING.md): custom wake-word model training.
- [AGENTS.md](AGENTS.md): development workflow and hardware safety guidance; `CLAUDE.md` links to it.

The web video defaults to JPEG quality 75 and at most 640 pixels wide, preserving aspect ratio
(`VIDEO_STREAM_JPEG_QUALITY`, `VIDEO_STREAM_MAX_WIDTH`). This reduces control-page bandwidth while
camera perception keeps its configured resolution. See the web API guide for overrides.

## 1) High-level architecture

### 1.0 Services and processes

The default layout has two systemd **user services** and five application processes: the native
daemon plus four Python processes. Disabling optional process isolation changes this layout.

```text
robot.service                              robosense.service (C++20)
  robotmain.py                               I2C bus-owner/scheduler thread
    behaviors, navigation, GPIO motors        IMU, encoder, floor pair, 8x8 ToF, battery
    command ingress, telemetry, HTTP UI       PCA9685 servo commands
    |-- mapping child                        libcamera capture thread
    |-- vision child                           -> camera frame ring
    `-- voice child                          Unix command socket + sensor shared memory
        openWakeWord or OpenAI Realtime

  Python consumers <---- robosense_py ----> native streams / frame ring / command socket
```

`robot.service` wants `robosense.service` and starts after it. The daemon is `PartOf=robot.service`,
so stopping or restarting the robot service also stops or restarts the daemon. Restarting the daemon
resets acquisition state, including IMU heading/bias and sensor initialization. The dependency uses
`Wants=`, not a guarantee that every sensor or the camera initialized successfully; inspect both logs.

The daemon owns the I2C bus and camera. Its bus thread schedules sensor transactions and services
servo writes between reads; camera capture runs independently through libcamera. Sensor streams
and camera frames are published to shared memory with monotonic timestamps. Python reads them via
`robosense_py`, and sends commands such as servo positions and IMU recalibration over a Unix socket.
The vision process performs image processing and owns the Coral accelerator when one is present;
it does not open the camera directly in native mode. Motors remain GPIO-controlled by Python.

The native daemon owns the bus and camera exclusively.
`PROC_MAPPING_PROCESS`, `PROC_VISION_PROCESS`, and `PROC_WAKEWORD_PROCESS` control other Python
process isolation. Set service environment overrides in `local/robot.env`: a shell assignment on
`systemctl` does not change the service environment.

Python child lifecycle is managed by `procs/supervisor.py`, with bounded restart and shutdown.
The C++ service has its own systemd restart policy. Sample ages and daemon heartbeats are checked
by readers so a stopped publisher does not leave permanently fresh sensor data.

### 1.1 Modules

| Area | Main implementation |
|---|---|
| State machine and orchestration | `robotmain.py`, `behaviors/` |
| Motion, STOP, and safety gates | `navigation/`, `robot_commands.py`, `robot_cancellation.py` |
| Native sensors, camera, and servo bus access | `robosense/`, `drivers/native_hub_proxy.py`, `robosense_py` |
| Servo motion and motor drivers | `drivers/servo.py`, `drivers/max14870_motor.py`, `drivers/power_outputs.py` |
| Perception and frame processing | `vision/vision_proc.py`, `vision/pipeline.py`, `vision/robotcamera.py` |
| Person and face models | `vision/persondetect.py`, `vision/facedetect.py`, `vision/edgetpu.py` |
| Mapping, localization, and planning | `mapping/`, `behaviors/localize.py`, `behaviors/goto.py` |
| Voice and speech | `audio_pipeline.py`, `audio_openai_realtime.py`, `robot_speech.py`, `voice_command_catalog.py` |
| Command ingress | `robo`, `test_injector.py`, `command_catalog.py` |
| Web UI and video | `web/server.py` (page: `web/static/index.html`), started by the parent process |
| Telemetry and host metrics | `robot_telemetry.py`, `telemetry_service.py`, `runtime_metrics.py`, `cpu_*.py`, `mem_health.py` |
| Python process lifecycle and shared memory | `procs/`, `mapping/proc.py`, `vision/vision_proxy.py` |

### 1.2 Hardware, wiring, and boot configuration

The tested robots use the following hardware. Equivalent replacements require their own driver,
wiring, and calibration validation; this is not a claim of compatibility with arbitrary peripherals.

| Function | Reference hardware |
|---|---|
| Computer | Raspberry Pi 4 or Raspberry Pi 5, **4 GB RAM minimum**, 64-bit OS |
| Drive | Two tracked DC motors with Pololu MAX14870 drivers; GPIO direction and hardware PWM |
| Head | Pan/tilt servos on a PCA9685-based SparkFun Auto pHAT |
| IMU | ICM20948, with a GPIO data-ready interrupt |
| Encoders | Dual encoder reader (ATtiny84) on the SparkFun Auto pHAT |
| Forward floor/obstacle sensing | Two downward-pitched VL53L4CD sensors |
| Overhead/depth sensing | Head-mounted VL53L5CX 8x8 ToF sensor |
| Battery monitor | INA226, with pack chemistry and calibration configured for the installation |
| Optional optical flow | PMW3901 on SPI0, chip select GPIO27; off unless the robosense TOML enables it ([OPTICAL_FLOW_PLAN.md](Documentation/OPTICAL_FLOW_PLAN.md)) |
| Camera | OV9281 mono global-shutter camera in the reference installations |
| Audio | USB microphone and speaker, using ALSA/PipeWire |
| Optional acceleration | Coral USB Accelerator for supported detection/recognition models |

Both the Pi 4 and Pi 5 examples use the custom motor PCB, with its enable/fault lines and switched
outputs. Pi 5 RP1 GPIO devices and PWM channel numbering differ from the Pi 4. Do not interchange the
profiles without checking the physical wiring.
GPIO pins, addresses, power requirements, and boot overlays are in
[hardware/HARDWARE.md](hardware/HARDWARE.md); measure head geometry after camera or servo changes.

## 2) Runtime behavior

At startup the parent configures logging and process supervision, starts mapping and vision when
enabled, attaches to the selected sensor backend, homes the head, initializes navigation and motion
estimation, starts telemetry and voice handling, and opens the command FIFO and web interface.
Native acquisition is already being started by systemd; Python attaches to its streams rather than
spawning a Python I2C child. A failed device initialization must be investigated in the service logs.

Python children use the `spawn` multiprocessing context. Each process owns its assigned resources;
voice opens audio devices, vision owns inference, and the native daemon owns I2C and camera capture.
Do not run competing hardware scripts alongside the services.

Behaviors run through a guarded state-machine dispatch. A behavior exception stops the motors and
returns to idle. Operator STOP cancels the motion controller directly, discards older queued
commands, and inhibits further motion until the interrupted behavior exits. STOP uses controlled
deceleration; it is not a guarantee of zero stopping distance.

### Behaviors and commands

| Command | Current behavior |
|---|---|
| `robo wakeup`, `robo list`, `robo stop` | Wake, list available commands, or interrupt the current action |
| `robo scan` | Patrol the saved map: drive to open spots across it and look around at each; explores first when there is no map |
| `robo explore` | Explore frontiers, then patrol the map as `robo scan` does; can bootstrap a new map |
| `robo goto <tag_id>` | Plan a route to a known AprilTag, drive it, and use visual fixes for the final approach (the log says why when arrival skips it) |
| `robo relocalize` | Recover a pose from known tags; options include `--no-move` and `--pan-sweep` |
| `robo find-april-tag` | Search for an AprilTag: a full turn in place, then patrol the map until one is in view, then approach it |
| `robo follow-line` | Follow the camera's line detection |
| `robo follow-face` | Lock onto the first face seen and follow only it with follow-me's steering; after 12 s lost, lock the next face |
| `robo follow-me`, `robo come-here` | Track one person, search when lost, and follow or approach to the configured distance |
| `robo security` | Patrol the map as `robo scan` does, watch for people during motion, face a sighting and hold; save alerts and optionally notify |
| `robo dance` | Continuous randomized 20–40° turns each side, occasional 360° spin, head bob at 60 BPM, laser on; experimental, enabled for operator trials (`DANCE_ENABLE`). |
| `robo halloween` | Costume behavior with sounds, map patrol, person pursuit, and overhead clearance checks |
| `robo dock`, `robo undock` | Go to the dock on the map (as `robo goto` does), find the dock tag, line up with straight drives and spins, step in and drive straight onto the dock; undock backs straight off and turns around ([DOCKING.md](Documentation/DOCKING.md)). The web page's Dock button and the low-battery return home run `robo dock` |
| `robo dock --here` | The dock approach only, from where the robot is, without the map route |
| `robo dock --check` | Log the robot's position relative to the dock line and the docked-pose calibration, without moving |
| `robo obstacle-stop <off\|on>` | Lift the obstacle stops for testing (at most `OBSTACLE_STOP_OVERRIDE_SEC`); cliff, floor-fault and tilt stops stay on |
| `robo manual-map`, `robo scan360` | Operator-controlled mapping and stationary sweep commands |
| `robo map` | Reserved wall-follow mode; currently stops and returns to idle with a not-implemented message |
| `robo map --clear/--save/--load/--list` | Map storage utilities; see `robo --help` for arguments |
| `robo get-status`, `robo people` | Read current status or person-map marks |

Security watches detector results during patrol moves. Person sightings interrupt patrol motion;
afterward the robot faces the sighting and holds. Hold/lost/rest durations are bounded by
`SECURITY_HOLD_*`. Alert speech, snapshots, and notifications have a separate cooldown. Notifications
require an operator-supplied ntfy topic and optional token in the service environment.

The person map is session-only and display-only: it records person/dog positions from camera
observations, and clears marks when the camera checks a spot and nobody is there. It does not
currently make the route planner avoid those marks. Range accuracy and detector false positives
remain validation items in the TODO list.

Passive tag fixes (`TAG_PASSIVE_FIX_ENABLE`, on by default) localize from a known AprilTag the robot
happens to stop in front of, in any behavior including manual driving, without turning or driving.
With the camera centred, the robot still and the tag within `RELOC_FIX_MAX_RANGE_CM` and
`RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG` of dead ahead, heading and position are fixed the way
`robo relocalize` fixes them after squaring up. A tag off to the side corrects position only, and
only while the heading is already trusted. Idle vision scans for tags at `TAG_PASSIVE_FIX_SCAN_HZ`
to feed it. See [Documentation/LOCALIZATION_PLAN.md](Documentation/LOCALIZATION_PLAN.md) §1.

### Awake and power saving

The robot-wide idle power policy (`POWER_SAVE_ENABLE`, on by default)
releases motor drivers and head-servo PWM and turns off IR LEDs and the laser after
`POWER_SAVE_IDLE_SEC` (15 seconds) idle. Commands and the wake word wake it; active behaviors,
conversations and motion hold it awake. Passive perception does not reset the timer. Sensors,
camera and audio keep running. See [Documentation/POWER_STATES.md](Documentation/POWER_STATES.md)
for brake retention, hardware limits and validation.

### Voice and audio

Public source exports omit the custom wake-word weights while their training provenance remains
unconfirmed. Supply licensed classifiers through `ROBO_WAKEWORD_MODEL_DIR`; see
[owwmodels/README.md](owwmodels/README.md). If required files are missing, the voice listener is
disabled with a startup warning; CLI/FIFO and web controls remain available.

`AUDIO_INTERFACE="OPENWAKEWORD"` is the base default. It uses ALSA capture through `pyalsaaudio`
and the configured custom classifiers in `voice_command_catalog.py`. The wake phrase is `rowbow`;
commands include scan, explore, go to, stop, sleep, list commands, relocalize, escape, and status.
For local "go to" commands, pause about a second before speaking a tag number from one through ten.
Face-follow has no dedicated voice trigger; use its CLI/FIFO command.

`AUDIO_INTERFACE="OPENAI_REALTIME"` uses the same local `rowbow` trigger, then starts a bounded
Realtime conversation. It loads only that wake classifier. Tools discover commands from the current
catalog, submit validated FIFO commands, read status, and capture a camera snapshot for `look`.
Set `OPENAI_API_KEY` in `local/robot.env`, never in tracked configuration. The Pi 5 example
selects this interface; the base default remains OpenWakeWord.
Each session logs what it heard (`realtime session heard:`, transcribed by
`OPENAI_REALTIME_TRANSCRIPTION_MODEL`), what it said (`realtime session said:`), each tool call it made, and each
start of speech it detected, so a command it sent can be traced to the words behind it. The text stays in the
robot's journal; `OPENAI_REALTIME_LOG_TRANSCRIPTS = False` turns it off.

Both interfaces decide `rowbow` the same way (`wake_detector.py`, `WAKE_*` in `config.py`): a
strong hit at 0.90 or above fires after two consecutive chunks; two distinct hits at 0.65 or
above, each lasting two chunks, fire within a five-second window. A speech detector gates `rowbow`
only, so noise alone cannot wake the robot and `stop` is never gated. Each candidate is logged once as `wake peak:` with its scores; tune from those lines.

The web UI's Mic toggle, under the camera pad (green listening, red off), or `robo listen <on|off>`
switches listening. While off, nothing on the mic is scored, so voice `stop` is unavailable too;
use the STOP button. An open Realtime session stops receiving audio and ends on its silence
timeout. Listening is on after every service start.

Speech uses the configured local Piper/espeak engine or the OpenAI agent's voice in Realtime mode,
with local fallback. `AUDIO_WAKEWORD_ENABLE` controls the listener; `ROBO_ENABLE_AUDIO=1` can force
it on. Audio device and PipeWire setup are documented in the setup guide.

## 3) Data flow diagrams

### 3.1 Sensor, camera, and motion data

```text
I2C sensors -> C++ robosense bus scheduler -> sensor shared-memory streams
camera     -> C++ libcamera capture       -> camera frame ring
                                                   |
                       robosense_py <--------------+
                         |          |
                         v          v
                NativeSensorHubProxy   vision child -> JPEG + detections/tags
                         |                    |                  |
                         v                    v                  v
                  navigation/odometry     behaviors         parent HTTP UI
                         |
                         +-> mapping child -> occupancy/evidence -> saved map + PNG
                         |
                         +-> GPIO motor PWM/direction

head commands -> robosense Unix socket -> C++ bus scheduler -> PCA9685
```

Readers check monotonic timestamps and heartbeat age. Tip-state transitions are read from the
native event ring using a cursor; they are not inferred solely from the latest sample. Mapping
updates go through the mapping worker, which owns persistence and rendering when isolated.

### 3.2 Perception and behavior

The vision process reads native camera frames,
applies the configured image pipeline, and publishes tags, detections, face results, and JPEG frames.
Behaviors consume those results rather than running independent detectors against the hardware.

Person detection and face finding use the Coral when available, with CPU/HOG fallbacks. Each has two models,
chosen in configuration: `PERSON_DETECT_MODEL` is `"yolox"` (YOLOX-Tiny, the default: higher recall on seated
and distant people and fewer look-alikes, ~10 ms slower) or `"ssd"` (SSD MobileNet v2), and
`FACE_DETECT_MODEL` is `"yunet"` (YuNet on the whole frame in one Coral call, the default: ~10 ms instead of
~120 ms, and better on small faces) or `"ssd"` (SSD face model on the frame plus 4x3 tiles). The score bars
follow the model (`DETECT_MIN_SCORES_BY_MODEL`). Face recognition can use Coral MobileFaceNet embeddings or
CPU dlib encodings; it is not always CPU-only.
Missing or invalid enrollment disables recognition for that database, not face detection. Faces
without a match are labeled `Unknown`.

One configured score bar per label (`DETECT_MIN_SCORES`, from the model's entry in
`DETECT_MIN_SCORES_BY_MODEL`) is applied by the person detector. Lower
scoring person clues are search hints, not confirmed people. Appearance fingerprints help follow-me
stay on one person. Follow-face locks onto one face by its Coral face embedding (`behaviors/face_lock.py`,
`FACE_LOCK_*`) and drives with follow-me's steering (`person_chase.plan_drive`, `FOLLOW_*`); the face's
range comes from the 8x8 zones under it, else its box width (`FACE_BOX_WIDTH_CM`). Detection rates depend on mode and backend; the person map also requests
background checks. Idle face/person watching requires the supported Coral detector combination.

### 3.3 Command path

```text
Voice -> command IDs or validated FIFO tokens --+
robo CLI -> FIFO tokens ------------------------+-> command ingress -> state machine -> behavior
Web controls -> FIFO tokens -------------------+
Operator STOP ------------------------------------> controller cancellation
```

The FIFO defaults to `$TMPDIR/robo_cmd.pipe` (normally `/tmp/robo_cmd.pipe`); `ROBO_CMD_FIFO` can
override it. Commands are parsed by `test_injector.py`, queued for the parent, and dispatched by
`robotmain.py`. Read-only status endpoints do not write the FIFO. Run `./robo --help` for the full
command list and arguments.

Manual drive/head jog is allowed only in idle or manual-map mode and does not preempt a running
behavior. The web D-pads and keyboard use keepalive leases: a dropped connection lets the lease
expire and motion stop. The keyboard uses arrow keys for driving and WASD for the head.

### 3.4 Roaming, hazard recovery, and corner escape

Explore, scan and security drive planned routes on the saved map. Each tick re-smooths the route from
the current pose into straight lines joined by arcs and drives the first one
(`navigation/route_follow.py`, shared with Go To); an in-place turn is used only where an arc does not
fit, or after a safety stop. Their recovery from failed moves is shared in `behaviors/route_drive.py`.
Every roaming behavior uses scan's patrol (`behaviors/scan.py`): scan, security, Halloween (between
chases) and AprilTag search (after its first full turn in place). Each stop is an open spot far from
the last few, and at each one the head sweeps across and holds still for tag fixes and new tags; the
patrol runs until `robo stop`. The patrol needs a saved map: with none, the behavior's dispatch runs
Explore first, and Explore hands off to that behavior once it has no reachable frontier left
(`robo explore` itself hands off to scan). Only scan writes the patrol's observations into the map.

Explore marks a new AprilTag only from a sighting with the head at home pan. At each frontier it reaches it looks
all the way around (four 8x8 pan sweeps, each followed by a 90-degree turn) and marks what is in view with the head
home after each sweep. Any new tag the camera sees while the head pans is noted by where it is on the map, and once
the look-around is done explore goes to each noted tag, nearest first: it turns toward it, centres the camera on it,
closes to marking range and marks it (`behaviors/localize.py::approach_tags_glimpsed`). A tag it fails to reach is not
retried for `NEW_TAG_APPROACH_RETRY_SEC`.

Gyro bias recalibration works the same way in every driving behavior: before each move (and each
steering command of follow-me, face follow, line follow, the tag approach and the Halloween chase),
`navigation/runtime.py::hold_for_gyro_recal` stops and holds still for `IMU_STATIONARY_RECAL_HOLD_SEC`
once the bias is stale.

Line follow and the tag approach steer continuously and check hazards with
`apply_shared_proximity_safety`, which turns away from a hazard and runs the corner escape after
repeated spin binds.
Floor-hazard recovery is shared by all of them through `hazard_backup_and_turn`: stop, back up by
`PROXIMITY_EDGE_BACKUP_IN`, then turn away from the floor sensor that fired. Forward gates still
apply to forward motion; the backup is not protected by rear sensors.

A floor-sensor cliff is also recorded on the map: a valid far reading, or an invalid reading with a
sensor range status (no return over a drop-off). A failed read (status < 0) is not mapped. Cliff
cells are saved in `map.npz` and come back blocked in the grids that Explore and Go To plan on, so
a replan does not route back over a cliff that the head ToF cannot see. Explore and scan save the map
at a cliff stop, before the backup and turn, and drop the target they were driving to: every cell of
that frontier (or that patrol stop) is blacklisted for the rest of the session, without the usual
blacklist expiry.

Corner escape uses IMU evidence of repeated bound spins and stuck counters to request the bounded
recovery in `navigation/escape.py`. It reverses to make room, scans with the head, and attempts a
forward arc. Retries reposition forward and rescan; repeated failure gives up and returns to idle.
A behavior that stops because the chassis will not move says "I am stuck", or "Battery too low to move"
when the pack reads at or below `BATTERY_TOO_LOW_TO_MOVE_PCT` (see `hardware/HARDWARE.md` §1).
Map writes are gated by behavior, and odometry uses measured movement rather than commanded travel.
See §8 for the remaining safety limits.

## 4) Logging and observability

Python emits category-prefixed logs through `robot_logging.py`, including command ingress, state
transitions, motion results, sensor ages, and periodic telemetry. The native daemon logs its own
bring-up, scheduler, device, camera, and recovery messages to its journal.

```bash
journalctl --user -u robot.service -u robosense.service -f --no-pager
robosense/build/robosense --stats
```

`--stats` reads the running daemon's socket and is safe alongside it. Check achieved rates,
late samples, sensor errors/recoveries, and camera drops against configured targets. Optional
InfluxDB publishing is handled by `telemetry_service.py`; configure its connection and credentials
locally. The web UI exposes host and robot status; endpoint details are in `Documentation/WEB_API.md`.

## 5) Tests and validation

Python lint, type checks, and unit tests run in GitHub Actions through
`.github/workflows/static-analysis.yml`. Never run the Python unit suite on a robot: imports can
have hardware or audio side effects, and `test/__init__.py` guards against that. Do not bypass the guard.

The native workflow, `.github/workflows/robosense.yml`, builds the C++ daemon and Python module,
runs fake-bus tests in plain, address/undefined-sanitizer, and thread-sanitizer configurations, and
runs clang-tidy. Neither CI suite establishes real stopping distance or validates a wiring change.

For hardware validation, review changes first, check startup logs and non-motion commands, and
use a controlled area for explicitly authorized motion. Calibration and diagnostic tools live in
`tools/`; follow each tool's prerequisites. Stop both services before a script opens the bus, camera,
audio devices, or Coral directly. Never start a second `robotmain.py` alongside the running service.

## 6) Service control

Both services run under the robot user's systemd manager:

```bash
systemctl --user status robot.service robosense.service
systemctl --user restart robot.service
journalctl --user -u robot.service -u robosense.service -n 200 --no-pager
```

A Python change needs a service restart. A C++ change also needs a rebuild before restarting:

```bash
cmake --build robosense/build
systemctl --user restart robot.service
```

Initial configuration/build commands and `robosense_py`'s `PYTHONPATH` are in the setup guide and
`robosense/README.md`. A build without libcamera support supplies no native camera frames.

### 6.1 Restart audit

```bash
./tools/restart_and_audit.sh 120 45
```

The arguments are the error-scan window and live-watch duration in seconds. Inspect the native
service journal as well as the robot-service audit. Confirm sensor/camera success messages and
fresh data; an active service alone does not establish healthy hardware.

## 7) Known caveats

- Peripheral support depends on the actual model, wiring, and configuration. Head geometry, encoder
  scale, battery settings, motor polarity, and PWM mapping require installation-specific validation.
- Device acquisition settings live in the daemon TOML; Python holds navigation and perception settings.
- Detector false positives and unvalidated person ranging can affect pursuit and security behavior.
- CPU-only perception has different rates from Coral acceleration. Hardware failure and stale-data
  recovery still require live validation; benchmark results are not guarantees.
- Bundled third-party code and model weights retain their own license terms. The root MIT license
  does not override restrictions on pretrained model weights.
- `robo map` wall-follow mode is not implemented; use scan, explore, or manual mapping as appropriate.

## 8) Safety ledger & deferred decisions

Current limitations are described here because mapping plans refer to this section. Open work is
tracked in `Documentation/TODO.md`. Configuration defaults are not a report of a running robot's state.

### Floor sensing, reverse, and tip detection

The downward VL53L4CD pair is the primary forward floor/obstacle gate. Missing, invalid, or stale
readings pause motion after the configured grace period; prolonged failures end the behavior.
The VL53L5CX is an overhead/depth guard, not a substitute for floor sensing. **Reverse has no rear
sensor protection. The committed tip state is report-only.** The tilt safety stop
(`TILT_STOP_ENABLE`, default ON) covers every driving behavior: it brakes forward motion while the
fast IMU tilt (robosense `fast_tilt_deg`) is at or above `TILT_STOP_DEG` (and when the IMU sample
is stale). It latches until the tilt stays under `TILT_STOP_CLEAR_DEG` for `TILT_STOP_CLEAR_SEC`, and
while it is tripped every motor stop brakes instead of coasting. Explore, scan, security, AprilTag
search, Halloween and goto then reverse `TILT_STOP_BACKUP_IN` and turn away. `TILT_STOP_MAX_STOPS`
stops within `TILT_STOP_WINDOW_SEC` end the behavior, so its blind reverse is bounded at
(`TILT_STOP_MAX_STOPS` - 1) x `TILT_STOP_BACKUP_IN` per window. Other behaviors only get the stop.
It does not gate spins or reverse. Hardware-validated on robot2 on 2026-11-05: full-speed jogs onto a
sneaker braked within 0.11-0.28 s of the fast angle passing 12 deg, and `robo explore` backed off and
turned away from the sneaker. Stopping distance on a real climb was not measured. Costume overhangs and changes to center of gravity require their own clearance and
stability checks.

With the idle power policy enabled (`POWER_SAVE_ENABLE`, on by default), power
saving releases the motor bridges even after a tilt stop. The forward safety gate remains latched,
but the robot can roll on an incline while coasting. See [POWER_STATES.md](Documentation/POWER_STATES.md).

### Dock and obstacle-stop override

Docking's steps and straight-in leg are sent with `obstacle_stop=False` so the robot can drive up to the charger,
which the floor pair reads as an obstacle. That drops only the obstacle stops (floor-pair obstacle, 8x8 overhead,
camera memory) and the approach governor for those moves; cliffs, floor-sensor faults, stale data and tilt still
stop them. Docking never reverses; `robo undock` reverses straight `DOCK_UNDOCK_CM` off the platform with no rear
sensor. `robo obstacle-stop off` drops the same obstacle stops for every forward move until
`OBSTACLE_STOP_OVERRIDE_SEC` passes, `robo obstacle-stop on`, or a restart.

### Corner escape

`ESCAPE_ENABLE=True` is the default. Review the test area before enabling roaming or escape.
The initial blind reverse is capped by `ESCAPE_BACKUP_IN` (12 in by default). Each arc is capped by
`ESCAPE_ARC_MAX_IN` (22 in), and each retry can reposition forward up to 24 in behind the forward gate.
One escape has at most three attempts: initial, same-direction retry, and opposite-direction retry.
This bounds commanded segment travel to 126 in with those defaults; it does not bound a sequence
of separate successful escape requests or measure physical stopping distance.

Arc success requires completion and trusted IMU rotation; encoder travel alone is insufficient
because tracks can slip. Repeated failures at the same location give up, and STOP is checked during
recovery. Map pose is fed from measured IMU/encoder odometry, including clearance-shortened arcs.

`ESCAPE_ARC_SPEED=1.0` can expose a stalled drive to full requested duty. Deep-pile carpet can
prevent spins and arcs from completing. Rear edge protection, stall exposure, and tip-stop behavior
remain unresolved hardware/safety limitations; do not treat earlier testing as coverage for a new area.
