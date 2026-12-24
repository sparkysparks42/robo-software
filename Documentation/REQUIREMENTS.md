# Robo Software Requirements

The requirements the robot's hardware and software system meets. `README.md` describes the architecture and the §8
safety ledger; the `*_PLAN.md` files hold the design of each area, and `Documentation/TODO.md` the open work.

**Conventions.** **MUST** / **MUST NOT** (and **SHALL NOT**) are hard requirements. **SHOULD** is the default. IDs
(`SAF-3`, `ARC-2`, ...) are stable and are not renumbered.

**Precedence.** Configuration values in `config.py` (and the daemon's `robosense/core/config.hpp`) are
authoritative over numbers quoted here or in any plan.

---

## 1. Scope and platform

| ID | Requirement |
|---|---|
| PLT-1 | Supported targets are Raspberry Pi 4 and Raspberry Pi 5 with at least 4 GB RAM, 64-bit Raspberry Pi OS (Debian 12 Bookworm), Python 3.11, and a C++20 toolchain. |
| PLT-2 | Board differences (GPIO chips, PWM channels, wiring, enable/fault lines) **MUST** live in configuration (`config_local.py`, `robot-configs/`, the robosense TOML), never in code branches keyed on hostname. |
| PLT-3 | `robosense` **MUST** follow these portability rules: dependencies only through `find_package` or pkg-config, libcamera as the only system dependency, GPIO through the kernel interface, no Pi-only libraries, config read from `/etc/robosense/`, writes only to `/dev/shm` and `/run`, platform code behind interfaces. |

## 2. Safety (motion and hardware)

These requirements take priority over every other section.

| ID | Requirement |
|---|---|
| SAF-1 | **Operator STOP** **MUST** cancel the motion controller directly, discard older queued commands, and inhibit motion until the interrupted behavior exits. Nothing may delay or bypass it. Long-running loops (behavior ticks, scans, waits, recovery) **MUST** check cancellation. |
| SAF-2 | **The forward floor gate is fail-closed.** Missing, invalid, or stale VL53L4CD readings **MUST** pause forward motion after the glitch grace (`FLOOR_SENSOR_GLITCH_SEC`). A sensor that does not recover within `FLOOR_SENSOR_RECOVER_SEC` **MUST** end the behavior. |
| SAF-3 | **Safety stops brake. They are never ramped or jerk-limited.** `_force_stop_motors()` and hazard stops are excluded from any smoothing, governor, or limiter. |
| SAF-4 | **Speed governors may only lower a cap.** A governor or estimator **MUST NOT** authorize motion, raise a cap, or override a hazard. A stale input **MUST** decay toward slower. |
| SAF-5 | **Stale data is never treated as fresh.** Every consumer of sensor or camera data **MUST** check the sample's own monotonic timestamp and the publisher heartbeat. On timeout, a wait **MUST** return "no data" (for example `drivers/sensor_freshness.fresh_distance_array`), never the cached sample. After a head pan, a frame captured after the pan is used. |
| SAF-6 | **Reverse has no sensor protection.** Reverse travel **MUST NOT** be unbounded: each reverse segment is capped by a configured distance (for example `PROXIMITY_EDGE_BACKUP_IN`, `ESCAPE_BACKUP_IN`), and retries are counted and bounded. |
| SAF-7 | **Autonomous travel is bounded.** Every recovery or behavior that adds travel has a bounded worst-case commanded distance (README §8 gives corner escape's). |
| SAF-8 | **Hazard recovery is shared.** Floor-hazard recovery **MUST** go through `navigation/runtime.py::hazard_backup_and_turn`: stop, back up the configured distance, then turn away from the sensor that fired. |
| SAF-9 | **The committed tip state is report-only.** The tilt safety stop (`TILT_STOP_*`, scope: every driving behavior) **MUST** use the fast tilt angle (robosense `fast_tilt_deg`, read by `drivers/tilt.py::TiltStopGate`), not the delayed committed tip state, and **MUST** fail closed on a stale IMU sample. Nothing stops on tip state. |
| SAF-10 | **A behavior exception stops the motors** and returns to idle. Behaviors **MUST** run through the guarded state-machine dispatch. |
| SAF-11 | **Manual jog** **MUST** be allowed only in idle or manual-map mode, **MUST NOT** preempt a running behavior, and **MUST** use expiring keepalive leases, so a dropped client stops motion. |
| SAF-13 | **Stall and success checks** **MUST NOT** rely on encoder travel alone where tracks can slip. Rotation success needs trusted IMU evidence. A stall check **MUST** be armed relative to the move's own target (see TODO §2). |
| SAF-14 | **Cliffs are remembered.** A floor-sensor cliff (a valid far reading, or an invalid reading with a range status) **MUST** be written to the map and come back blocked in planning grids. A failed read (status < 0) **MUST NOT** be mapped as a cliff. |

## 3. Architecture and ownership

| ID | Requirement |
|---|---|
| ARC-1 | **One owner per device.** The native daemon owns I2C and the camera, the vision child owns inference and the Coral, the voice child owns audio, and Python owns motor GPIO. No code may open a device another process owns. |
| ARC-2 | **Native acquisition only.** `robosense`, through `drivers/native_hub_proxy.py`, is the sole sensor backend. The daemon is configured by its TOML, not by Python sensor constants. |
| ARC-3 | **Module boundaries hold:** `robotmain.py` handles startup and loop timing, `navigation/` controls movement, `behaviors/` holds policy, `drivers/` owns hardware, `vision/` processes camera data, `mapping/` owns the map and its persistence, and `web/` serves the control page and its HTTP API. Behaviors consume published vision results and **MUST NOT** run their own detectors against the hardware. |
| ARC-4 | **Shared helpers.** Head geometry goes through the shared head-geometry helpers (servo commands are not physical angles), and fresh-frame waits, roaming (`behaviors/scan.py`'s patrol), route following (`navigation/route_follow.py`, `behaviors/route_drive.py`), gyro recalibration (`hold_for_gyro_recal`) and hazard recovery through their shared implementations. |
| ARC-5 | **Hardware imports are deferred,** so every module imports on a machine with no hardware. |
| ARC-6 | **Python children** **MUST** use the `spawn` context and be managed by `procs/supervisor.py` with bounded restart and shutdown. Restart loops **MUST** be bounded. |
| ARC-7 | **Command ingress is single-path.** Voice, CLI (`robo`), and web controls **MUST** produce validated FIFO tokens or command IDs parsed by `test_injector.py`. Every command is in the catalog (`command_catalog.py`, and `voice_command_catalog.py` if it is voiced), so `robo list`, `--help`, and the Realtime tools discover it. Read-only endpoints **MUST NOT** write the FIFO. |
| ARC-8 | **Map persistence** **MUST** go through the mapping worker when it is isolated. Map writes **MUST** be gated by behavior and by localization (LOC-5), and odometry **MUST** feed measured movement, not commanded travel. |

## 4. Robustness and observability

| ID | Requirement |
|---|---|
| ROB-1 | Each hardware device can fail on its own. Initialization **MUST** be guarded, recovery **MUST** be bounded (counted resets and retry intervals), and a failed device **MUST** degrade its feature, not crash the service. |
| ROB-2 | **The success path logs.** A feature **MUST** log when it works (bring-up, first sample, fix acquired), so a clean log can be told apart from a silent one. Failures **MUST** log enough to diagnose without a debugger. |
| ROB-3 | Logs **MUST** use `robot_logging.get_logger` with a category prefix. The C++ daemon logs to its journal through its stderr logger. |
| ROB-4 | A rate-critical loop **SHOULD** expose achieved rate and lateness (as `robosense --stats` does), and tunables that affect motion **SHOULD** be published to telemetry. |
| ROB-5 | Optional features (Coral, face enrollment, wake-word weights, OpenAI Realtime, ntfy, InfluxDB) **MUST** degrade gracefully when absent, with one clear startup warning. CLI, FIFO, and web control **MUST** keep working. |

## 5. Configuration

| ID | Requirement |
|---|---|
| CFG-1 | Defaults are in `config.py` and `robosense/core/config.hpp`. A robot's own settings are in the repo's gitignored `local/` folder: `config_local.py`, `robosense.toml`, `robot.env`. |
| CFG-2 | Service environment overrides **MUST** be in `local/robot.env`, not a shell assignment or a file elsewhere on the system. |
| CFG-3 | Acquisition settings live in the daemon TOML; navigation and perception settings live in Python. Shared geometry or data-shape settings **MUST** agree. |

## 6. Privacy, secrets, and licensing

| ID | Requirement |
|---|---|
| PRV-1 | Secrets (`OPENAI_API_KEY`, ntfy tokens, InfluxDB credentials) come only from the service environment. |
| PRV-2 | The person map is session-only. Person or face data **MUST NOT** be persisted or sent off the robot unless that is an explicit, documented, operator-enabled feature (as security alerts are). |
| LIC-1 | Original code is MIT, with an SPDX header (`mike costa <mike@mike-costa.com>`). Sounds and photos in `images/` are CC BY 4.0. Third-party code and weights keep their own terms, recorded in `THIRD_PARTY_NOTICES.md`, `LICENSES/`, and `LICENSES/model-manifest.json`. |
| LIC-2 | The code **MUST** work without the InsightFace-derived recognizer, which public exports omit, and without the wake-word classifiers (the voice listener is then disabled). |

## 7. Performance budgets

Current reference figures (robot2, from `robosense --stats`).

| ID | Budget |
|---|---|
| PRF-1 | IMU at its configured rate (about 225 Hz) with p99 interval jitter under 1 ms and no sustained lost samples. Encoder at 50 Hz, floor pair at 20 Hz, 8x8 at about 5 Hz. |
| PRF-2 | Camera at its configured rate (125 fps on the OV9281) with 0 dropped frames in steady state. |
| PRF-3 | A sensor reset or 8x8 firmware reload **MUST NOT** stall the other bus tasks. |
| PRF-4 | Whole-system CPU **SHOULD** leave headroom for Coral-less perception on a 4 GB Pi 4. |

## 8. Localization and perception

The goal: the robot knows where it is well enough to build and use a house map, using camera place recognition and
object landmarks between tag sightings.

### 8.1 Pose

| ID | Requirement |
|---|---|
| LOC-1 | **The pose is planar:** x, y, and heading. Estimators **SHOULD NOT** add 6-DoF state. The robot is flat, and the gyro already measures rotation well. |
| LOC-2 | **One pose estimator.** Encoders and gyro carry the pose; tag fixes and place fixes correct it, each with a stated uncertainty. No second module may own or overwrite the pose. |
| LOC-5 | **The map is never written while the robot is not localized.** The robot is localized once a tag or place fix (or a map reset, which defines the origin) has set the pose since it was last unknown: at startup, after a map load, or when drift has grown the position uncertainty back to unknown. Until then no occupancy, path, floor-sensor, 8x8 or tag-mark write reaches the map, whatever the behavior; the pose itself keeps moving, so the robot can still drive to a tag to localize. |

### 8.2 Place recognition and object landmarks

| ID | Requirement |
|---|---|
| LOC-3 | **Place recognition gives pose fixes without tags.** Camera keyframes **MUST** be saved with their poses. A recognized place yields a pose fix through the same path as a tag fix, with a larger stated uncertainty. A match **MUST** pass geometric verification (enough inlier matches, consistent with the current pose uncertainty) before it is used. It **MUST** be usable by startup relocalization. As with tag fixes, a head pan command **MUST NOT** enter a place pose: keyframes and place queries **MUST** be taken with the head home and still. |
| PER-1 | **Object landmarks.** Detected objects (for example couch, chair, refrigerator, TV, bed, table, piano, stairs) **MUST** be placed on the map from their bearing and range, and **SHOULD** be used as coarse, room-level location cues. They **MUST NOT** be treated as being as precise as a tag. A correction made from an object landmark carries its own, larger uncertainty. |

### 8.3 Camera obstacle detection

| ID | Requirement |
|---|---|
| PER-3 | **The camera adds obstacles the 8x8 cannot see** (black, thin, or specular). A camera obstacle **MUST** feed the existing hazard stop path, and **MAY** only add a hazard. It **MUST NOT** clear, delay, or override a ToF or floor-sensor hazard (SAF-4). |
| PER-4 | **Visual stairs detection only adds information.** It **MUST NOT** replace or relax the floor-sensor gate or cliff memory (SAF-2, SAF-14). |

### 8.4 Platform

| ID | Requirement |
|---|---|
| LOC-4 | **Pi 5 features are gated.** A localization or perception feature that needs the Pi 5's CPU **MUST** be config-gated, and on a Pi 4 it **MUST** degrade gracefully (ROB-5). |

## 9. Behaviors

| ID | Requirement |
|---|---|
| BEH-1 | **One roam pattern.** Scan, security, Halloween (between chases) and tag search (after its 360° spin) roam through scan's patrol (`behaviors/scan.py::patrol_tick`). Patrol stops are chosen on the saved map with clearance from walls and unknown space (`SCAN_STOP_CLEARANCE_CM`), spread away from recent stops (`SCAN_VISIT_MEMORY`, `SCAN_STOP_SPREAD_CAP_CM`). At each stop the robot stops and looks around before driving on. |
| BEH-2 | **Routes are driven as lines joined by arcs.** Goto, explore and the patrol follow a smoothed route (`navigation/route_follow.py`), re-planned each tick. Grid cells **MUST NOT** be driven one at a time as separate spin and drive steps. |
| BEH-3 | **Route failures are handled once.** Hazards, spin stalls, cliffs and corner escape on a route go through `behaviors/route_drive.py::drive_route_step`. A target that cannot be reached is blacklisted with an expiry (`EXPLORE_BLACKLIST_EXPIRE_SEC`), and every retry is bounded (SAF-7). |
| BEH-4 | **No map, explore first.** A roaming behavior started with no saved map runs explore, which hands off to that behavior automatically once no frontier is reachable. Explore started on its own hands off to scan. The handoff changes the main state, so it is visible in telemetry. |
| BEH-5 | **Only mapping behaviors write the map.** Explore, scan, map space and manual map write to it (subject to LOC-5). Security, Halloween and tag search read the map and **MUST NOT** write to it. |
| BEH-6 | **Gyro recalibration is one hold.** When the gyro bias is due for recalibration, every autonomous driving behavior stops and holds still through `navigation/runtime.py::hold_for_gyro_recal` (`IMU_STATIONARY_RECAL_HOLD_SEC`): route followers before each move, steering behaviors (follow-me, come-here, face follow, line follow, tag approach, Halloween chase) before each steering command. Dance, manual jog and test routines do not hold. |
| BEH-7 | **A behavior may tighten, never loosen, a hazard distance.** A per-move overhead stop distance (`overhead_stop_cm`, as Halloween uses for its costume) **MAY** only stop the robot sooner than the controller's default (SAF-4). |
