# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

# Robot configuration constants (behavior-preserving defaults)

import os
from typing import Optional

# Wake-word command IDs
OWW_COMMAND_ROBO = 1
OWW_COMMAND_SLEEP = 2
OWW_COMMAND_APRIL = 3
OWW_COMMAND_LINE = 4
OWW_COMMAND_GOTO = 7   # navigate to a known AprilTag's standoff position (robo goto <tag_id>)
OWW_COMMAND_SCAN = 12
OWW_COMMAND_STOP = 13
OWW_COMMAND_FACE = 14
OWW_COMMAND_LIST_COMMANDS = 15
OWW_COMMAND_RELOCALIZE = 16
OWW_COMMAND_SECURITY = 17
OWW_COMMAND_MAP = 18   # robo map: a stub (behaviors/map_space.py)

# Servo channels
SERVO_PAN = 1
SERVO_TILT = 0

# State machine
STATE_IDLE = 0
STATE_WAITING_COMMAND = 1
STATE_APRIL_TAG = 2
STATE_FOLLOW_LINE = 3
STATE_SCAN_SPACE = 4
STATE_SLEEP = 5
STATE_FOLLOW_FACE = 6
STATE_SECURITY = 7
STATE_MAP_SPACE = 8
STATE_EXPLORE = 9
STATE_GOTO = 10   # waypoint-following navigation to a known AprilTag (Workstream E, robo goto <tag_id>)
STATE_MANUAL_MAP = 11   # operator jogs by hand while the live map keeps growing (robo manual-map)
STATE_HALLOWEEN = 12   # roam, chase any person in view with the ghost sound looping (robo halloween)
STATE_DANCE = 14   # bounded rhythmic turns and head motion (robo dance)
STATE_FOLLOW_ME = 13   # drive after a person: follow (robo follow-me) or come to them once (robo come-here)
STATE_DOCK = 15   # arc onto the dock line and drive straight onto the dock (robo dock; DOCK_* below)

# Robot-wide idle power policy; operator-verified and enabled by default.
POWER_SAVE_ENABLE = True
POWER_SAVE_IDLE_SEC = 15.0
# Only these optional switched outputs are disabled along with IR_LED_OUTPUTS.
POWER_SAVE_OUTPUTS = ("laser",)

# Audio settings
RATE = 16000
CHUNK = 1600

# goto-digit state machine (audio_pipeline.py::CheckForAudioCommand): after the "Go_To" wake-word
# model fires, how long to wait for a digit model ("one".."ten") before falling back to a bare
# OWW_COMMAND_GOTO (behaviors/goto.py's existing "No destination given" refusal), same as if the
# operator had said "go to" alone. Documentation/TODO.md's "Voice: goto-digit state machine" design sketch.
GOTO_DIGIT_WINDOW_SEC = 3.0

# Loop pacing (stability)
MAIN_LOOP_SLEEP_SEC = 0.02

# Runtime log category controls
LOG_ENABLE_ERRORS = True
LOG_ENABLE_WARNINGS = True
LOG_ENABLE_INFO = True
LOG_ENABLE_TELEMETRY = True
# Off by default -- verbose, per-detection diagnostics (e.g. every AprilTag sighting's pose_err,
# not just the ones that get marked). Flip to True (or override in config_local.py) when actually
# characterizing something like the 2026-09-14 AprilTag pose_err investigation.
LOG_ENABLE_DEBUG = False

# Journalctl log cadence controls (set <= 0 to disable a stream)
LOG_METRICS_EVERY_SEC = 10.0
# Sensor journal logging: the four sensor streams (imu/encoder/proximity/tof) are consolidated into
# ONE [TELEMETRY][sensors] line at LOG_SENSORS_EVERY_SEC (default 1Hz) instead of one line each (which
# stacked to ~5 lines/sec). Set the per-stream rates to 0.0 to disable their individual lines; set
# LOG_SENSORS_EVERY_SEC to 0.0 to silence sensor logging entirely. InfluxDB publish rates
# (TELEMETRY_*_EVERY_SEC) are separate and unchanged. (2026-07-24)
LOG_SENSORS_EVERY_SEC = 1.0
LOG_IMU_EVERY_SEC = 0.0
LOG_ENCODER_EVERY_SEC = 0.0
LOG_PROXIMITY_EVERY_SEC = 0.0
LOG_BATTERY_EVERY_SEC = 0.0     # 0.0: rely on the battery(...) field folded into LOG_SENSORS_EVERY_SEC
LOG_CPU_EVERY_SEC = 0.0         # 0.0: rely on TELEMETRY_CPU_EVERY_SEC publish; set >0 for journal visibility
LOG_MEM_EVERY_SEC = 0.0         # 0.0: rely on TELEMETRY_MEM_EVERY_SEC publish; set >0 for journal visibility
LOG_DRIVE_ENCODER_EVERY_SEC = 1.0
# Documentation/BALANCE_PLAN.md Phase 1: local journal visibility for the balance measurement (InfluxDB may not
# be reachable/watched during a hands-on validation session). 0.0 disables it; only meaningful
# while BALANCE_TELEMETRY_ENABLE is also on (no balance sample exists otherwise).
LOG_BALANCE_EVERY_SEC = 0.0     # was 0.5 during the 2026-09-17 validation session; back to off now
LOG_UPTIME_EVERY_SEC = 60.0
# I2C bus health: one [TELEMETRY][i2c] line per window with cadence AND read duration for all four
# shared-bus streams (imu/encoder/proximity/8x8). Cheap (one line per window) and it is the only
# instrument that can distinguish bus contention from CPU/GIL contention -- see
# drivers/rate_stats.py. Override per-run without a redeploy for a tighter measurement window:
#   systemctl --user set-environment I2C_RATE_LOG_EVERY_SEC=5 && systemctl --user restart robot
# then `unset-environment` + restart to return to the default. (2026-08-02)
LOG_I2C_RATES_EVERY_SEC = float(os.environ.get("I2C_RATE_LOG_EVERY_SEC") or 10.0)
# Same idea, for the stage-4 vision process's measurement harness (see PROC_VISION_PROCESS below).
# Override the same way: VISION_RATE_LOG_EVERY_SEC=2 for a tighter window during shadow-mode testing.
LOG_VISION_RATES_EVERY_SEC = float(os.environ.get("VISION_RATE_LOG_EVERY_SEC") or 10.0)
# Mapping odom journal lines ("event odom" / "odom fused") fire on every odometry delta, incl. tiny
# idle IMU drift. Throttle each to this rate (the pose/odom update itself is NOT throttled, only the
# log). Set 0.0 to disable. (2026-07-24)
LOG_MAPPING_ODOM_EVERY_SEC = 1.0
# "event floor-obstacle" / "event floor-edge" fire once per floor sensor per mapping poll, i.e. up
# to ~2x PROXIMITY_POLL_HZ lines/sec, and robo parked in front of a wall holds that rate for as long
# as it sits there. Throttle PER LABEL (2026-08-03, operator: it spams the logs) -- per label so a
# rare floor-edge is never hidden behind a stream of floor-obstacle, since an edge is the less
# recoverable hazard. The barrier point and event_barrier_idx are NOT throttled, only the print, so
# the map is unchanged and gaps in idx= show how many lines were suppressed (the line also carries
# suppressed=N). Set 0.0 to log every event.
LOG_MAP_BARRIER_EVENT_EVERY_SEC = 2.0

# InfluxDB publish control
INFLUX_ENABLE = True
TELEMETRY_RUNTIME_EVERY_SEC = 10.0
TELEMETRY_TOF_EVERY_SEC = 0.1
TELEMETRY_IMU_EVERY_SEC = 0.1
TELEMETRY_ENCODER_EVERY_SEC = 0.1
TELEMETRY_BATTERY_EVERY_SEC = 5.0  # the value itself only changes at BATTERY_POLL_HZ (<=1Hz)
TELEMETRY_CPU_EVERY_SEC = 10.0  # temp/throttle bits change slowly; no need to poll faster
TELEMETRY_MEM_EVERY_SEC = 1.0   # RAM utilization tracked at 1Hz
TELEMETRY_CPU_USAGE_EVERY_SEC = 1.0  # per-core + overall + trailing-1-minute CPU busy %
TELEMETRY_LOG_SENSORS_IN_SLEEP = True

# Mapping defaults
MAP_INITIAL_WIDTH_CM = 600   # grid starts here (renamed from MAP_WIDTH_CM 2026-09-08); grows from it
MAP_INITIAL_HEIGHT_CM = 600
MAP_CELL_CM = 5
MAP_OBSTACLE_CM = 20
ROBOT_WIDTH_CM = 19.05   # 7.5 in
ROBOT_LENGTH_CM = 29.21  # 11.5 in

# --- navigation & mapping upgrade: storage (Workstream A, NAV_MAP_UPGRADE_PLAN.md, 2026-09-08) ---
# Growable grid: MAP_INITIAL_*_CM above is the starting size; ensure_capacity() pads the grid by
# MAP_GROW_CHUNK_CM at a time as the robot explores, up to the MAP_MAX_*_CM safety valve (not a
# target -- sized for the operator's ~2000 sqft space, doc §4). RAM is not the constraint here
# (measured on-hardware in the doc: the grid at the cap is 640KB float32, ~0.2% of one child's RSS)
# -- CPU is, hence the separate MAP_RAYCAST_MAX_CM cap and the vectorized raycast in map2d.py.
MAP_MAX_WIDTH_CM = 2000
MAP_MAX_HEIGHT_CM = 2000
MAP_GROW_CHUNK_CM = 200
MAP_RAYCAST_MAX_CM = 250   # promoted from map2d.py's old bare `250.0` literal; value unchanged
# Persistence (doc D-12): one atomic map.npz (uncompressed np.savez -- doc measured
# savez_compressed at a 24x penalty, 106ms vs 4.5ms, to shrink a 640KB file, not worth the trade)
# plus a non-authoritative meta.json for human debugging. export_json() writes the old single-file
# JSON shape on request, for tools/ compatibility -- never called on the hot save path.
MAP_DIR = "maps/current"
MAP_ARCHIVE_DIR = "maps/archive"   # `robo map --clear` moves MAP_DIR here rather than deleting it
MAP_SAVED_DIR = "maps/saved"   # named snapshots for `robo map --save/--load <name>`, one per
                                # physical space -- unlike MAP_ARCHIVE_DIR's timestamped auto-
                                # archives, these are operator-named and never auto-created
MAP_FORMAT_VERSION = 2   # bumped from the implicit v1 JSON-only shape; load() refuses on mismatch
# PNG rendering is decoupled from saving the grid (doc §4.1 fix 3): the grid persists on every
# save() call (cheap after the npz switch), but the PNG only regenerates at most this often.
# Lowered 5.0 -> 1.0 on 2026-09-24 (operator request: web UI felt sluggish, effectively capped at
# 0.2Hz regardless of the client-side 1Hz poll in web/static/index.html pollMap). Measured real
# render() cost against the live map on this hardware: ~138ms on a 240x200 grid, in the isolated
# mapping subprocess (PROC_MAPPING_PROCESS) -- ~14% duty cycle on one core even at 1Hz, plenty of
# headroom. No point rendering faster than the client ever polls.
# 2026-09-25: this interval was only ever consulted when a behavior called save(), so the web map
# still froze through every blocking step (drive segment, spin, sweep) and moved in jumps. The
# mapping process now renders on its own clock whenever something drawn changed
# (SimpleMapper.render_if_due, mapping/proc.py) -- this is the actual render rate while mapping.
MAP_RENDER_EVERY_SEC = 1.0
# Workstream F: render output is bounded to a pixel budget instead of a fixed upscale multiplier,
# so a large mostly-unknown grid doesn't produce a huge blank image -- render_grid_to_image()
# crops to the known extent first, then scales that crop up to fit within this many pixels on its
# longer side. 1600 is the plan doc's own example value, not yet tuned against a real filled map.
MAP_RENDER_MAX_PX = 1600
# Tag glyph on the rendered map (operator request 2026-09-23, to spot a tag whose STORED heading is
# off): a short line across the tag's face (MAP_TAG_FACE_CM wide, perpendicular to its heading)
# plus an arrow along the heading itself (theta_deg, the tag's outward face normal in map frame).
# A correct tag's face line lies along its wall and its arrow leaves the wall square to it.
# MAP_TAG_HEADING_RAY_CM = 0 draws the plain dot instead.
MAP_TAG_HEADING_RAY_CM = 20.0
MAP_TAG_FACE_CM = 10.0

# Log-odds occupancy sensor model (Phase 2)
# Each value is a probability, converted to log-odds increments at import time.
MAP_LOG_ODDS_OCCUPIED = 0.85   # p(occupied | ray hits cell)
MAP_LOG_ODDS_FREE     = 0.45   # p(occupied | ray passes through cell)
MAP_LOG_ODDS_CLAMP_MAX = 0.97  # cap cell certainty at 97% occupied
MAP_LOG_ODDS_CLAMP_MIN = 0.03  # cap cell certainty at 3% occupied

# Temporary test mode
ENABLE_TEST_MODE = False

# Scan angle convention (+1 normal, -1 mirrored pan fix)
MAP_PAN_SIGN = 1

# CLI-only test command IDs
OWW_COMMAND_TEST_MOVE_BOX = 101
OWW_COMMAND_TEST_MOVE_CROSS = 102
OWW_COMMAND_PRIMITIVE_SPIN = 103
OWW_COMMAND_PRIMITIVE_DRIVE = 104
OWW_COMMAND_TEST_MOTOR_DIR = 105
OWW_COMMAND_TEST_MOTOR_CHANNELS = 106
OWW_COMMAND_IMU_RESET = 107   # zero IMU heading (robo imu reset)
OWW_COMMAND_IMU_RECAL = 108   # recalibrate IMU gyro bias (robo imu recal)
OWW_COMMAND_PRIMITIVE_ARC = 109  # encoder-terminated arc (robo arc <in> <bias> [speed])
OWW_COMMAND_ESCAPE = 110      # run the corner-escape ladder standalone (robo escape)
OWW_COMMAND_JOG_DRIVE = 111   # hold-to-move drive jog (robo jog <fwd|rev|cw|ccw|stop>, web D-pad)
OWW_COMMAND_JOG_CAM = 112     # hold-to-move camera jog (robo cam <up|down|left|right|center|stop>)
OWW_COMMAND_MARK_TAG = 113    # mark visible/given AprilTag's position into the live map (robo mark-tag [id])
OWW_COMMAND_MAP_CLEAR = 114   # archive the current map and start a fresh one (robo map --clear)
OWW_COMMAND_EXPLORE = 115     # frontier-based exploration (robo explore)
OWW_COMMAND_CAM_SET = 116     # jump the camera to an exact pan/tilt angle (robo cam set <pan> <tilt>)
OWW_COMMAND_MAP_SAVE = 117    # snapshot the live map to a named slot (robo map --save <name>)
OWW_COMMAND_MAP_LOAD = 118    # archive the live map and resume a named slot (robo map --load <name>)
OWW_COMMAND_GET_STATUS = 119  # speak battery/heading/tip status (robo status, "get status" keyword)
OWW_COMMAND_VOLUME = 120      # set speech/system output volume, 0-100 (robo volume <0-100>, web UI)
OWW_COMMAND_MANUAL_MAP = 121  # enter manual-drive mapping (robo manual-map, web "Manual Map")
OWW_COMMAND_SCAN360 = 122     # one 360-degree 8x8 ToF scan into the live map, manual-map only (robo scan360)
OWW_COMMAND_HALLOWEEN = 123   # roam, chase any person in view with the ghost sound looping (robo halloween)
OWW_COMMAND_PEOPLE_CLEAR = 125  # drop every person/dog mark from the map (robo people --clear)
OWW_COMMAND_FOLLOW_ME = 126   # follow the person in view, keeping FOLLOW_DISTANCE_CM (robo follow-me)
OWW_COMMAND_COME_HERE = 127   # look for a person, drive to them, stop (robo come-here)
OWW_COMMAND_POWER_OUTPUT = 128  # switch a PCB FET output on/off (robo output <name> <on|off>)
OWW_COMMAND_LISTEN = 129     # wake-word listening on/off (robo listen <on|off>, web mic button)

OWW_COMMAND_DANCE = 130     # rhythmic turns, head sway/bob and laser (robo dance)
OWW_COMMAND_DOCK = 131      # approach and drive onto the dock (robo dock), or report the dock pose (robo dock --check)
OWW_COMMAND_OBSTACLE_STOP = 132  # obstacle stops off for testing / back on (robo obstacle-stop <off|on>)
OWW_COMMAND_UNDOCK = 133    # back straight off the dock and turn around (robo undock)

# Enabled at the operator's request for the Robot2 hardware trial; not yet verified.
DANCE_ENABLE = True
DANCE_DURATION_SEC = 0.0     # 0 = dance until STOP (optional positive time limit)
DANCE_BPM = 120.0             # fixed rhythm; no microphone analysis
# Match the torque proven necessary for scan clearing turns (SCAN_CLEAR_SPIN_SPEED).
# Keep a constant request so velocity keepalives preserve the existing launch ramp.
# Do not taper below the installed spin torque: that stalls before the IMU endpoint.
DANCE_SPIN_SPEED = 1.0
DANCE_SWING_MIN_DEG = 20.0   # alternate left/right targets relative to the starting heading
DANCE_SWING_MAX_DEG = 40.0   # magnitude sampled uniformly from [20, 40] each swing
DANCE_FULL_SPIN_PROBABILITY = 0.08  # chance per swing to add a full 360-degree turn
DANCE_SWING_TOLERANCE_DEG = 3.0
DANCE_SWING_TIMEOUT_SEC = 8.0  # each leg remains bounded even with no whole-routine limit
DANCE_MOTION_TTL_SEC = 0.15  # motor deadman if main-loop ticks stop
DANCE_HEAD_HZ = 10.0
DANCE_HEAD_YAW_DEG = 45.0    # physical excursion either side of home
DANCE_HEAD_ELEVATION_OFFSET_DEG = 12.0  # bias upward to allow a wider bob within autonomous limits
DANCE_HEAD_SWAY_BEATS = 8.0
DANCE_HEAD_BOB_BEATS = 4.0  # down/up extrema one second apart at 120 BPM
DANCE_HEAD_MAX_RATE_DEG_SEC = 45.0
DANCE_HEAD_BOB_DEG = 18.0    # physical elevation excursion either side of home

# discard an auto-detected mark-tag reading older than this (no explicit id given)
MARK_TAG_STALE_SEC = 0.5

# Validity gate for a live tag range/bearing observation before trusting it to place a map-frame
# landmark (auto-mark during `robo map`/`robo explore`, see behaviors/localize.py::auto_mark_visible_tags).
# range_cm <= this is treated as "0 or degenerate" (dt_apriltags can report a near-zero pose_t on
# a bad solve); range_cm above this is rejected because pose estimation from a single tag_size
# assumption (mapping/tag_map.py::detect_with_pose_default) degrades badly at long range/grazing
# angle -- not yet measured on hardware how noisy it actually gets at robo map's roaming distances,
# so this starts conservative. Revisit once there's real data.
MARK_TAG_MIN_RANGE_CM = 5.0
MARK_TAG_MAX_RANGE_CM = 200.0

# mapping.tag_map.tag_observation_quality: 2026-09-14 field investigation into an auto-marked tag
# landing on the wrong wall (AGENTS.md's AprilTag map-marking section). Both UNMEASURED first-cut
# values -- revisit once enough marked-vs-actual position data exists to fit real weights.
# TAG_QUALITY_MAX_INCIDENCE_DEG clamps the view-angle-vs-tag-normal term before cos() so a
# pathological input can't flip the whole score negative (89, not 90, to stay off the exact zero).
TAG_QUALITY_MAX_INCIDENCE_DEG = 89.0
# TAG_QUALITY_POSE_ERR_SCALE: chosen so every pose_err actually measured on hardware so far
# (1e-8 to 7e-6, see behaviors/localize.py's field-finding docstring) moves this factor by <1%,
# since that data showed pose_err is a weak/noisy signal on its own -- not something to weight
# heavily -- while a hypothetically much worse reading (1e-3+) still gets a real penalty.
TAG_QUALITY_POSE_ERR_SCALE = 1000.0

# --- navigation & mapping upgrade: relocalization (Workstream B, NAV_MAP_UPGRADE_PLAN.md) ---
# `robo relocalize` (behaviors/relocalize.py): a real position fix against any already-known
# (persistently mapped) tag, not just HOME_TAG_ID. Reuses MARK_TAG_MIN_RANGE_CM above for the
# near-zero-degenerate gate rather than adding a near-duplicate constant.
# RELOC_FIX_MAX_RANGE_CM is tighter than MARK_TAG_MAX_RANGE_CM (200) -- a pose FIX is more
# accuracy-critical than a rough landmark mark ("take the fix from close range", plan §5.3). Not
# yet measured on hardware, revisit once real data exists.
RELOC_FIX_MAX_RANGE_CM = 100.0

# Operator directive 2026-09-16: pan_offset_deg (bearing_deg/normal_bearing_deg + this, to convert
# a camera-frame sighting to chassis frame when the pan servo isn't at CAM_HOME_PAN_DEG) is NOT
# trusted as a substitute for actually being centered -- "I don't trust the camera offset vs
# reality at this time, and the only thing we know for sure is that we can trust when the camera
# is centered." Two real bugs already came out of leaning on this arithmetic instead (2026-09-15's
# "74-102cm pose jumps... silently drop that offset", and this session's no_move heading-path
# reintroduction of the same class of bug) -- rather than keep patching correctness of the offset
# math itself, a sighting this far off-center is no longer used to compute bearing/position AT
# ALL: try_pose_fix_from_visible_tags now treats "off-center" exactly like "too far" -- the moving
# path must physically square up first (reusing _approach_known_tag's own centering step, which
# already runs regardless of range), the no_move path refuses outright (nothing to move with) and
# leaves it to `--pan-sweep`'s outer loop to find a position closer to true center instead. Small,
# not zero -- allows for minor real-world pan-servo positioning slop right at home rather than
# requiring bit-exact alignment.
RELOC_FIX_MAX_PAN_OFFSET_DEG = 2.0

RELOC_FIX_SAMPLES = 3               # average this many readings before trusting a fix
RELOC_FIX_SAMPLE_INTERVAL_SEC = 0.15   # ~ the vision child's own publish cadence

# Reject a tag sample whose underlying vision frame is older than this (2026-09-16, operator
# finding). Every tag-sampling call in behaviors/localize.py reads vision_proxy.latest_tags()
# immediately after a pan move or chassis spin settles, with no prior check that the published
# data was actually CAPTURED after that move finished -- if vision's own publish cadence lags the
# settle, a leftover frame from the PREVIOUS pan angle (or whichever tag used to be in view
# before a spin) can get silently misattributed to the new position. Hardware-observed: repeated
# "expected tag_id=2... saw tag_id=3 instead" while approaching tag 2, right after the
# camera/chassis had been pointed toward tag 3. Same class of bug
# navigation/escape.py::_fresh_distance_array already guards against for the 8x8 ToF array --
# this is the AprilTag camera's equivalent. Set below LOCALIZE_PAN_SETTLE_SEC (0.35s): by the
# time a sample is taken, at least that long has already been waited out, so a healthy ~10Hz
# vision publish cadence should have delivered something newer than this well within that wait --
# older than this at read time is a real signal something is stale, not just normal buffering.
#
# 0.3 -> 0.6 on 2026-10-27 (hardware, `robo relocalize` facing tag 1 at 60cm): AprilTag mode runs
# ~5-7Hz, not ~10Hz (frame p95 300ms + ~130ms detect), so reads aged 0.30-0.51s were rejected as
# stale -- every "no usable tag samples" in that test was this, never a missed detection, and it
# sent a robot already facing the tag into a pan sweep. The before-the-move case this guards is now
# closed at every sample site by waiting for a frame captured after the move (wait_for_fresh_tags,
# behaviors/localize.py::_await_still_frame), so this is only a backstop for a stalled vision child.
RELOC_FIX_MAX_TAG_AGE_SEC = 0.6

# Operator finding 2026-09-16: after --no-move confirmed the fix MATH is tight and --pan-sweep
# showed real error reappearing, live testing surfaced why -- "occasionally the servo oscillates
# when the pan goes to center... it always eventually stops" and/or "not enough general settle
# time between pan movements and picture snapshot." Both are the same underlying gap: a FRESH
# (per RELOC_FIX_MAX_TAG_AGE_SEC) sample can still be captured while the camera is physically
# still moving/wobbling -- freshness alone doesn't mean settled. RELOC_FIX_SAMPLES readings that
# individually pass every existing check (single tag, fresh, right id) but disagree with EACH
# OTHER are the signature of that -- a truly settled camera produces consistent readings, an
# oscillating one doesn't. _sample_tag_observation checks the spread across one round's samples
# against these and, if too wide, waits RELOC_FIX_SETTLE_RETRY_SEC and resamples an entirely new
# round, up to RELOC_FIX_SETTLE_MAX_ROUNDS times -- self-adapting to however long the real
# settling takes (covering hypothesis 2 for free) rather than guessing a single bigger fixed
# sleep, and specifically catches transient oscillation (hypothesis 1) since a still-wobbling
# camera won't pass consecutive rounds either. Never hangs forever: past the round budget, the
# last round's (still averaged) reading is used anyway rather than refusing outright, same
# never-refuse-on-noise philosophy RELOC_FIX_SAMPLES's own averaging already had. Not yet
# hardware-tuned -- these spreads/rounds are a reasonable starting guess, revisit once live data
# exists on how wide a genuinely-still-settling reading spreads vs. normal sensor noise.
RELOC_FIX_SAMPLE_MAX_SPREAD_CM = 8.0
RELOC_FIX_SAMPLE_MAX_SPREAD_DEG = 4.0
RELOC_FIX_SETTLE_MAX_ROUNDS = 4
RELOC_FIX_SETTLE_RETRY_SEC = 0.5

# `vision_proxy.set_mode()` is fire-and-forget -- hardware-measured 2026-09-15: up to ~3s between
# a caller requesting MODE_APRILTAG and the vision child actually starting to publish tag
# detections. `try_pose_fix_from_visible_tags` waits (bounded by this) for
# `vision_proxy.latest_mode()` to actually report the switch before its first sample, so a
# single-shot caller (`robo relocalize`) doesn't give up in well under a second thinking no tag
# is visible when really the vision child just hasn't started looking yet ("relocalize failed
# immediately, didn't even try to look around" -- the multi-position pan sweep
# `localize_before_roaming` uses for `robo map`/`robo explore`/`robo goto` usually outlasted this
# race by accident, which is why only the single-shot path exposed it).
RELOC_MODE_SWITCH_TIMEOUT_SEC = 3.0

# `robo map` resuming a non-empty persisted map (D-8/§5.1): a bounded in-place pan sweep, trying
# for a fix at each position, before roaming is allowed. Settle time matches the precedent set by
# ESCAPE_SECTOR_SERVO_SETTLE_SEC (0.35s) for a servoJump's real travel time -- not independently
# measured for this specific sweep, revisit if fixes seem to miss tags that were briefly in frame.
LOCALIZE_PAN_SETTLE_SEC = 0.35

# Operator finding 2026-09-16: "no usable tag samples" logged at a pan sweep's one CORRECTLY
# CENTERED, at-rest position, while the tag was visibly boxed on the live camera feed at that
# same instant. "That's a very fundamental problem that should never happen. There's no reason to
# not have a fresh frame at that location if the sequencing is correct." Root cause:
# LOCALIZE_PAN_SETTLE_SEC above is a single GUESSED duration covering two different things at
# once -- the servo's own mechanical settle time, and however long the vision child's
# capture/detect/publish pipeline happens to take to deliver a frame captured after the move.
# Sampling right after that fixed sleep gambles the guess covered BOTH; when vision's own latency
# that moment exceeded the margin, every sample in the round came back stale/empty even though
# the tag was right there. RELOC_FIX_VISION_FRESH_MAX_WAIT_SEC bounds a NEW active wait
# (behaviors/localize.py::_wait_for_fresh_tags) that replaces the guess with an explicit check
# for the actual event -- poll vision_proxy.latest_tags_age_sec() until it proves a frame was
# captured after the move, instead of a fixed sleep followed by hoping. Generous relative to
# LOCALIZE_PAN_SETTLE_SEC since it only needs to fire on the tail of the distribution (vision
# publishing slower than usual that moment), not the common case.
RELOC_FIX_VISION_FRESH_MAX_WAIT_SEC = 1.0

# Bounded chassis-rotation fallback for the pan sweep above (plan §5.3: "the in-place tag search
# must be thorough -- full pan sweep plus bounded chassis rotation... search in place only, never
# drive to hunt for a tag"). If a full pan sweep finds nothing, spin in place and sweep again,
# rather than giving up when the robot simply isn't facing anywhere near a known tag.
# CW (positive, per robo spin's own +=CW convention) per plan §5.2: CCW slips far worse on carpet
# and caps out around 400-440 deg, so prefer CW wherever the direction is a free choice here.
# 90deg steps for 3 rounds covers a full 360deg circle (90*4 positions incl. the start) with
# comfortable overlap against one pan sweep's own real angular coverage (the ~60deg pan arc plus
# the camera's own ~52deg HFOV on each end, roughly 110-140deg per position) -- not independently
# measured on hardware yet, revisit if a known tag is ever missed despite being in the room.
LOCALIZE_CHASSIS_SPIN_DEG = 90.0
LOCALIZE_CHASSIS_MAX_SPINS = 3
# En-route tag fixes (explore after each segment, goto on its route): a known tag in view is approached and fixed from
# only when the pose needs it -- its position sigma has drifted to EN_ROUTE_FIX_MIN_SIGMA_CM, or the last fix (any
# kind, passive ones included) is EN_ROUTE_FIX_MAX_AGE_SEC old. Otherwise the robot keeps to its route.
EN_ROUTE_FIX_MIN_SIGMA_CM = 30.0   # the bar keyframes and anchors are taken under
EN_ROUTE_FIX_MAX_AGE_SEC = 300.0

# Approach-before-fix (plan §5.3: "approach the tag before taking the fix... reuse the existing
# followAprilTag approach path, then take the fix at short, consistent range"). Previously this
# was NOT wired in -- a tag seen beyond RELOC_FIX_MAX_RANGE_CM was simply refused, even though
# the operator's own read is that a robot that spots a known tag too far away should drive closer
# rather than give up (2026-09-09). Implemented as a bounded spin-to-bearing + drive-partial-
# distance + re-sample loop in behaviors/localize.py (not literally `followAprilTag`, which is
# pixel-diameter-based open-loop steering built for the main-loop's per-tick apriltag-search mode
# -- this reuses the already-computed range_cm/bearing_deg instead, and the same safety-gated
# blocking robotSpin/robotDriveDistance primitives Workstream D's segment-driving already uses).
# SEARCHING for a tag stays in-place-only per §5.3; this only drives toward a tag ALREADY spotted
# and identified.
# 2026-09-20 fix: this loop originally reused MARK_TAG_MAX_RANGE_CM (200) as the per-round "still
# worth trying" ceiling -- but that check runs on the FRESH sample taken right after each round's
# spin, before that round's own drive ever happens, so a tag whose first sighting already exceeded
# 200cm aborted on round 1 without ever driving a single cm closer, defeating the entire point of
# a multi-round approach. Confirmed on hardware: HOME_TAG_ID's tag was repeatedly spotted by
# robo explore at 260-434cm and NEVER auto-marked all session -- every single approach attempt
# immediately logged "too far to trust at all, giving up" with zero driving. bearing_deg degrades
# far less than range_cm at distance, so it's still fine to steer by even when range/pose isn't
# yet trustworthy enough for a landmark -- RELOC_FIX_APPROACH_START_MAX_RANGE_CM is a separate,
# more permissive ceiling for "still worth spinning/driving toward"; MARK_TAG_MAX_RANGE_CM keeps
# gating the actual trusted fix/mark (auto_mark_visible_tags, try_pose_fix_from_visible_tags)
# completely unchanged.
RELOC_FIX_APPROACH_START_MAX_RANGE_CM = 500.0  # ceiling to even keep trying to close distance
# A NEW tag (approach_and_mark_new_tag) farther than RELOC_FIX_APPROACH_START_MAX_RANGE_CM is not
# turned toward at all, and one whose approach failed is not tried again for this long: explore and
# scan pass the same tag tick after tick.
NEW_TAG_APPROACH_RETRY_SEC = 120.0
RELOC_FIX_APPROACH_TARGET_CM = 70.0    # drive to comfortably inside RELOC_FIX_MAX_RANGE_CM (100)
RELOC_FIX_APPROACH_MAX_ROUNDS = 50     # hard cap on spin+drive+resample rounds per approach attempt
# A round whose range is not down by PROGRESS_MIN_CM versus the best seen so far counts as stalled; this many
# in a row ends the approach. Bearing is deliberately NOT a progress measure (carpet spins make it noisy).
RELOC_FIX_APPROACH_MAX_STALLED_ROUNDS = 3
RELOC_FIX_APPROACH_PROGRESS_MIN_CM = 10.0
RELOC_FIX_APPROACH_MAX_STEP_CM = 100.0  # cap on any single drive segment

# Operator directive 2026-09-16, hardware finding: "it turned beyond the tag which seemed odd...
# the robot thinks it's pointing in a different direction than it actually is." Root cause:
# _approach_known_tag returned as soon as range_cm was in bounds, with NO check that the tag was
# actually centered -- its original job was only ever "get close enough" (range), with centering
# a pure side effect of the drive-toward loop; once "off-center but already in range" started
# triggering this SAME function (see try_pose_fix_from_visible_tags), the very first sample after
# one rough, untrusted-pan-offset-based spin got accepted immediately, residual bearing and all
# (hardware-observed: a fix applied with bearing_deg=-19.5, nowhere near centered). Operator spec:
# "record the relative location of that april tag based on the location of the camera pan at that
# time, then return the camera to home position, then turn in that direction, then relocalize
# once the tag is in the approximate center of the frame" -- i.e. the rough offset-based aim is
# only ever a STARTING point, never the final trusted measurement; centering must be VERIFIED
# (and corrected, re-aiming off the fresh chassis-frame bearing each round) before accepting
# anything. Small, not zero -- allows for normal spin/mechanical imprecision rather than requiring
# bit-exact centering; shared by _approach_known_tag and _face_tag_for_heading (both square up on
# a tag the same way, just for different reasons -- range vs. heading-solve quality).
# 5.0 -> 8.0 on 2026-09-23 (operator-approved, hardware finding): 5.0 sat BELOW the spin deadband
# (SPIN_COAST_COMP_DEG=6.0 -- a commanded spin under ~6deg completes instantly without moving), so
# any residual bearing between 5 and ~6deg could never be corrected: three no-op re-aims, give up,
# and the fix fell back to a stale dead-reckoning heading (a 54cm-wrong relocalize after a map load).
# 8.0 keeps a 2deg margin above the deadband so a 6-8deg re-aim (coast-only, imprecise) can't thrash,
# while the tag stays near image center for the normal-bearing heading solve. Bearing itself is
# accurate off-center: 1deg of bearing error is ~1.7cm at RELOC_FIX_MAX_RANGE_CM (100cm).
# Keep this >= SPIN_COAST_COMP_DEG + margin if either ever changes.
RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG = 15.0   # raised 8 -> 15 2026-10-08 (operator)

# Re-acquire sweep for a tag lost mid-approach (real hardware finding, 2026-09-09: after driving
# ~55cm toward a known tag, the very next re-sample found nothing -- the tag likely drifted just
# outside the camera's narrow ~52deg HFOV from a small residual heading error, not a real
# disappearance). Much narrower than the full localize-search pan sweep (MAP_HAZARD_SWEEP_ARC_DEG)
# since the tag was dead ahead moments ago -- this is "look a little to each side," not "search
# the room." Camera-only, no chassis motion, same as the rest of the search machinery.
RELOC_REACQUIRE_PAN_ARC_DEG = 40.0
RELOC_REACQUIRE_PAN_STEP_DEG = 10.0

# Solve robot heading FROM a known tag's orientation at relocalize time (plan Workstream B step
# 2), instead of only ever trusting dead-reckoning theta. A single tag sighting only gives 2
# measurements (range, bearing) for the robot's 3 unknowns (x, y, theta) -- with this off, the
# position-only fallback can only ever hold theta FIXED and solve (x, y) around it, which cannot
# correct heading drift by construction. Since dead-reckoning theta (gyro integration) drifts
# over a long session with nothing else to correct it, this flag is what makes relocalize able to
# do the one thing it exists for, not an optional refinement -- confirmed 2026-09-15 by a real
# regression while it was briefly off: three independent position-only relocalize fixes converged
# tightly (~1cm) on a position beyond a mapped wall, i.e. self-consistently wrong because nothing
# was correcting the stale theta feeding every fix.
#
# mapping/tag_map.py::tag_normal_bearing_from_pose_R's sign (both n_z, 2026-09-09, and n_x,
# 2026-09-15) is hardware-confirmed -- see that function's docstring for both derivations. The
# n_x confirmation used a real OFF-AXIS sighting (~20deg bearing against tag 1) specifically
# because the earlier dead-on test geometrically could not have caught a wrong sign there.
RELOC_SOLVE_HEADING_FROM_TAG = True

# --- navigation & mapping upgrade: planner (Workstream C, NAV_MAP_UPGRADE_PLAN.md) ---
# mapping/planner.py: costmap + A* path planner, shared by frontier exploration (D), `robo goto`
# (E) and return-to-home (G) once those exist. Pure module, no hardware imports -- these
# thresholds are the only "tuning" it has.
#
# PLAN_OCCUPIED_PROB/_FREE_PROB deliberately equal MAP_LOG_ODDS_OCCUPIED/_FREE (0.85/0.45) --
# those are exactly the probability a cell reads after ONE occupied/free vote, before any
# accumulation. Anything tighter would mean a single sensor hit isn't trusted either way, which is
# wrong on both sides: one obstacle hit should be enough to block a cell (safety), and early in a
# mapping session most free cells will have exactly one pass, not many.
PLAN_OCCUPIED_PROB = 0.85
PLAN_FREE_PROB = 0.45
# D-16: unknown = blocked for goto -- if the only route runs through unexplored space, the honest
# answer is "run robo map first," not a guess. Frontier exploration (D) needs the opposite (treat
# unknown as the thing being sought, not an obstacle) -- override per-call, don't change this.
PLAN_UNKNOWN_IS_BLOCKED = True
# Robot circumscribed radius = sqrt((ROBOT_WIDTH_CM/2)^2 + (ROBOT_LENGTH_CM/2)^2) = 17.44cm,
# ~4 cells at MAP_CELL_CM=5 -- matches NAV_MAP_UPGRADE_PLAN.md's own figure.
PLAN_INFLATION_CM = 17.4
# Neither of these is measured -- no `robo goto` exists yet to validate against. Reasonable
# starting guesses; revisit once Workstream E lands and produces real paths to look at.
# Measured from the spin centre. The lens is 12.7 cm ahead of it, so 30 left the camera ~17 cm from a 10 cm tag:
# it fills
# the 38 deg vertical view and the tag drops out of sight (goto-final 'no usable tag samples', 2026-10-08). 45 keeps the
# camera ~32 cm out, where `find april tag` stops (APRILTAG_SUCCESS_DIAMETER_PX 220 ~ 31 cm).
PLAN_GOAL_STANDOFF_CM = 45.0
PLAN_START_REPAIR_MAX_CM = 25.0
# Frontier-reachability-only inflation (mapping/frontier.py::_plan_choice), 2026-09-18 (operator
# directive) -- NOT used by robo goto, which keeps the full PLAN_INFLATION_CM margin unchanged.
# PLAN_INFLATION_CM is the robot's CIRCUMSCRIBED radius (safe for any orientation, any approach
# angle) -- at MAP_CELL_CM=5 that inflates ~4 cells from every wall, so a corridor/doorway
# narrower than ~2x that (~35cm) is entirely sealed off in the costmap and A* reports it
# unreachable, even though it is real, walkable space that genuinely got detected as a frontier
# (detection and reachability are separate checks -- see select_frontier's own docstring).
# Operator live-observed several such corridors staying gray forever, with explore declaring "no
# more frontiers" while real unexplored space remained just past the pinch point. Same half-width-
# plus-margin approximation SCAN_OVERHEAD_HALF_WIDTH_CM already uses (ROBOT_WIDTH_CM/2 + margin) --
# less conservative than the circumscribed radius, but a frontier approach is usually roughly
# head-on down the corridor's own axis, not an arbitrary-angle worst case. This only changes
# whether A* is willing to CONSIDER a narrow path when picking a frontier target -- the live
# proximity/ToF safety gates on the actual drive primitives (safety=True) are completely
# unaffected, so a corridor that's too tight in reality still safety-stops exactly as before; it
# just gets counted (and, with the map-scoped blacklist fix alongside this, remembered) as a real
# attempt instead of the planner refusing to try it at all. Unmeasured -- revisit once real
# exploration runs exist to tune against, same status PLAN_INFLATION_CM itself once had.
EXPLORE_FRONTIER_INFLATION_CM = 12.0   # ROBOT_WIDTH_CM/2 (9.5) + margin
# Explore's last-resort retry before declaring "complete", for BOTH frontier and refresh planning.
# build_costmap rounds inflation UP to whole cells and dilates a square, so 12cm is really 3 cells
# (15cm, ~21cm on diagonals). 2026-10-14 (hardware): a dining-room lane between splayed chair legs
# and the wall -- plainly open in a photo -- was sealed by that padding around stray leg/wall
# speckle, leaving an 8-cell island with 68 frontiers still on the map, and explore announced
# "Exploration complete". 10cm = 2 cells, still >= ROBOT_WIDTH_CM/2, reopened the whole map in a
# replay of that saved grid. Live proximity/ToF safety gates still guard the actual drive.
EXPLORE_TIGHT_INFLATION_CM = 10.0

# --- robo scan: map patrol (behaviors/scan.py, mapping/patrol.py), also security's movement ---
# Explore hands off to this when no frontier is reachable. Stops are reachable cells on a
# SCAN_STOP_SPACING_CM grid with SCAN_STOP_CLEARANCE_CM to the nearest wall or unknown space, scored
# by distance from the nearest of the last SCAN_VISIT_MEMORY stops (capped at SCAN_STOP_SPREAD_CAP_CM)
# plus their own clearance, so the patrol spreads out and stops in the open (the clearance and then
# the travel floor are relaxed in a space too small for them). Unmeasured starting values.
SCAN_PATROL_SPEED = 0.7               # every patrol line, arc and spin (EXPLORE_SEGMENT_SPEED's value)
SCAN_STOP_CLEARANCE_CM = 30.0
SCAN_STOP_MIN_TRAVEL_CM = 100.0
SCAN_STOP_SPACING_CM = 20.0
SCAN_STOP_SPREAD_CAP_CM = 300.0
SCAN_VISIT_MEMORY = 6
SCAN_LOOK_HOLD_SEC = 1.5              # head home and still at a stop, after its sweep, for tags and people
# Look-arounds in a row with nowhere reachable to go (the map has sealed the robot in) before scan
# stops. Reset whenever a stop is planned.
SCAN_BOXED_IN_MAX_LOOKS = 2

# --- navigation & mapping upgrade: frontier exploration (Workstream D, NAV_MAP_UPGRADE_PLAN.md) ---
# `robo explore` (behaviors/explore.py + mapping/frontier.py): replaces the random 55-115 deg turn
# `robo map` uses with goal-directed navigation toward the boundary between known and unknown
# space. None of these five are hardware-measured yet -- same status RELOC_FIX_MAX_RANGE_CM and
# PLAN_GOAL_STANDOFF_CM had before their own workstreams shipped. Revisit once real exploration
# runs exist to tune against.
EXPLORE_MIN_FRONTIER_CELLS = 4          # ~20cm at MAP_CELL_CM=5 -- ROBOT_WIDTH_CM/MAP_CELL_CM.
# Lowered from 20 (~100cm) 2026-09-16, operator live-observed: a real ~40in-wide passage leading
# to an unexplored room got filtered out entirely and explore reported "exploration complete"
# with real house left unmapped behind it. At the moment a frontier is first detected, only a
# sliver of the passage's mouth is actually known-free -- the room beyond hasn't been seen yet --
# so its cluster can easily fall under a 20-cell floor even though the passage itself is more than
# wide enough to drive through. Floor is now sized to "can the robot physically fit," not "is this
# probably just sensor speckle."
#
# 20 was itself raised from 3 on 2026-09-10 for a real but DIFFERENT problem: tiny leftover scraps
# right at the edge of a just-swept area each burn a full EXPLORE_VIEWPOINT_SWEEP_SECTORS sweep
# before the next one, which looks like a hung spin-sweep loop even though real (glacial) progress
# is happening. That symptom is cosmetic, not a correctness bug -- the 2026-09-09 degenerate-
# target-retirement fix (mapping/frontier.py's docstring, "always ranked below every candidate
# that requires real travel") already retires each scrap after one sweep rather than looping
# forever on it. If lowering this floor brings back a lot of visible time spent on tiny nooks,
# that tradeoff (slower, but sees the whole house) is preferable to declaring complete early with
# real passages unexplored -- revisit only if it turns out NOT to be, once more real runs exist.
EXPLORE_FRONTIER_SCORE_K_CM = 100.0   # denominator constant, cluster_size / (path_cm + k)
EXPLORE_HYSTERESIS_BONUS = 0.2        # score bump for the currently-pursued target
EXPLORE_TARGET_MAX_FAILURES = 3       # consecutive segment failures before blacklisting a target
# Consecutive explore segments that fault with the chassis held (drive stall, or a drive/spin timeout
# after the spin-stall check found no way out) before a corner escape. The first is retried by a
# replan before the escape.
EXPLORE_STUCK_FAULTS_BEFORE_ESCAPE = 2
# 2026-09-18 (operator directive): a blacklisted point is now map-scoped, not session-scoped (see
# robotmain.py's OWW_COMMAND_MAP_CLEAR/_LOAD -- it resets there, not on every new `robo explore`)
# so a genuinely permanent obstruction is not re-attempted every single session. But a home is not
# static -- furniture gets moved, people walk through, and the SLAM map itself can simply have the
# wrong boundary at a spot that later resolves as more of it gets seen -- none of those are
# "permanent," and a map-clear-only reset would leave explore stuck avoiding a spot forever with
# no way to notice it's clear again short of wiping the whole map. Every blacklist entry now also
# expires after this many seconds (behaviors/explore.py tracks a per-cell timestamp, not just
# membership), giving both cases a real chance to self-correct without needing an operator to
# intervene. 10 minutes: long enough that one map-clear-scoped session doesn't immediately
# re-thrash on the same failing target tick after tick, short enough that a later session (or a
# long-running one past EXPLORE_MAX_SESSION_SEC) gets a fresh look. Unmeasured -- revisit once
# real multi-session runs exist to tune against.
EXPLORE_BLACKLIST_EXPIRE_SEC = 600.0
# 2026-09-18 (operator directive, live-observed): a navigation SPIN FAULT (the controller's own
# demand-relative stall detector -- wheels turned, chassis did not) is carpet traction on a large
# in-place turn, not evidence of being wedged the way navigation/escape.py's corner-escape ladder
# exists to recover from. Confirmed live: escape's own sector scan found 50-100cm clear in every
# direction, every single time this fired in one session -- the robot was never boxed in, a spin
# just stalled -- yet the failure still ran the full reverse+relocate ladder built for an actual
# corner. behaviors/explore.py::_recover_from_spin_stall checks the SAME sector scan first: if the
# forward sector really is open, it just drives forward (or arcs, if the nudge itself gets
# safety-stopped despite the scan) to break whatever momentarily locked the wheels, rather than
# escalating straight to the heavier maneuver. Only falls through to the normal failure-counting/
# corner-escape path when the scan says it ISN'T actually clear.
EXPLORE_SPIN_STALL_MIN_CLEAR_CM = 40.0   # forward sector needs at least this much to try the nudge
EXPLORE_SPIN_STALL_NUDGE_IN = 6.0        # short forward drive, or arc outer-track length
EXPLORE_SPIN_STALL_MAX_IN_A_ROW = 3      # spin-stall recoveries with no good segment between -> stuck, stop
EXPLORE_VIEWPOINT_SWEEP_SECTORS = 4   # 4 x (pan sweep + 90deg CW spin) at each reached viewpoint
# During that look-around explore notes every new tag the camera sees at each pan step of the 8x8 sweep and goes to
# them afterwards (behaviors/localize.py::approach_tags_glimpsed). At each pan step the sweep waits up to this long
# for a camera frame captured after the head settled.
EXPLORE_TAG_GLIMPSE_WAIT_SEC = 0.4
# Same 1 Hz wall-clock throttle (mapper.maybe_save) as scan's SCAN_MAP_SAVE_EVERY_SEC: explore's
# blocking moves give it no fixed tick rate to gate saves on.
EXPLORE_MAP_SAVE_EVERY_SEC = 1.0
# Fresh-map bootstrap only (behaviors/explore.py): PROC_MAPPING_PROCESS's RemoteMapper only
# ENQUEUES update_from_point_cloud/save -- the child process does the actual raycasting + npz
# write, with no ack back to the caller. Confirmed live 2026-09-18: the very next tick's
# read_persisted_grid() reliably won that race on a just-cleared map, reading the pre-sweep
# (empty) file, so detect_frontiers found nothing and explore declared "exploration complete"
# having driven nowhere -- the grid on disk a moment later had the full sweep's data. Every LATER
# replan already tolerates the same staleness fine (mapper.maybe_save's own throttle means a
# replan is ALREADY expected to sometimes read slightly-stale-but-substantial data) -- this is
# the one transition where "zero data" becomes "some data," so it is the one place that needs to
# actually wait for the write to land. Same order of magnitude as RELOC_FIX_SAMPLE_INTERVAL_SEC/
# RELOC_MODE_SWITCH_TIMEOUT_SEC's identical "wait for an async child to catch up" shape, applied
# to the mapping process instead of the vision one.
EXPLORE_BOOTSTRAP_GRID_WAIT_INTERVAL_SEC = 0.15
EXPLORE_BOOTSTRAP_GRID_WAIT_TIMEOUT_SEC = 3.0
# 30min backstop -- the doc's own full-coverage estimate is 35min-2hr, so this deliberately forces
# resuming across sessions (Workstream A's whole point), rather than aiming to finish in one go.
EXPLORE_MAX_SESSION_SEC = 1800.0
EXPLORE_MAX_DISTANCE_IN = 6000.0      # ~500ft backstop -- a genuine safety cap, not expected reach
# Real bug, found live 2026-09-10: select_frontier only ever offered ONE candidate cell per
# cluster (the centroid), so a frontier whose centroid happens to fall inside costmap obstacle
# inflation (common -- frontiers border unknown space, which is often right where nearby clutter
# gets detected too) was skipped ENTIRELY even with an empty blacklist, no matter how much open,
# reachable area the rest of the cluster covered. select_frontier now tries a few more of a
# cluster's own cells before giving up on it, but ONLY as a fallback when the normal single-
# candidate pass finds nothing at all -- bounding the extra A* cost to the rare "about to declare
# complete" moment instead of paying it on every ordinary tick.
EXPLORE_FALLBACK_MAX_CANDIDATES = 8
# 2026-09-10, operator request while iterating on explore near furniture: explore drives at 0.7
# (MOTION_MIN_SPEED=0.6 is the floor the ramp-assist can sustain without stalling); scan's patrol uses
# the same value (SCAN_PATROL_SPEED). `robo goto` keeps its own speed.
MAP_ROAM_SPEED = 0.7          # robo map: continuous forward roam + turn-away/backup, all of it
EXPLORE_SEGMENT_SPEED = 0.7   # robo explore: every spin + drive segment, including viewpoint sweeps

# 2026-09-17, operator finding: watching the live video during `robo explore`, tags were clearly
# visible/identified on camera but never got marked. Root cause -- mapping/planner.py's
# simplify_path() deliberately string-pulls a route into the FEWEST possible straight segments
# (to minimize spin count, its own docstring's whole point), so one segment can be several
# metres long; `auto_mark_visible_tags`/`try_pose_fix_from_visible_tags` only run ONCE, right
# after the ENTIRE (blocking) segment finishes. A tag glimpsed only partway through a long
# straight run -- clearly boxed in the live feed -- is no longer in view (or long since stale)
# by the time that single post-segment check happens, so it's never sampled at all. Capping how
# far a single tick drives toward the current waypoint (behaviors/explore.py re-evaluates and
# re-drives the SAME waypoint next tick if not yet reached) turns one long blocking drive into
# several shorter ones, checking for tags after every hop instead of only at the far end.
# Re-aiming at the same straight-line waypoint every hop costs nothing real -- navigation's own
# `_handle_spin` short-circuits a nearly-zero spin_deg immediately (no motor motion at all), so
# this doesn't reintroduce the per-spin odometry error simplify_path was built to avoid; it only
# adds more drive/stop points along a route that was already going to be driven. 100cm chosen to
# comfortably undercut the range most tags first get a usable pose at (~100-130cm, observed on
# hardware) without making hops so short they add excessive tick overhead for no benefit.
EXPLORE_SEGMENT_MAX_HOP_CM = 100.0

# --- navigation & mapping upgrade: robo goto (Workstream E, NAV_MAP_UPGRADE_PLAN.md) ---
# `robo goto <tag_id>` (behaviors/goto.py): waypoint-following navigation to a known AprilTag's
# standoff position, sharing mapping/planner.py's costmap+A* with Workstream D. Goto has exactly
# ONE destination per session (unlike explore's many candidate frontiers), so a single replan
# counter bounds the whole session rather than a per-target failure count. None of these three are
# hardware-measured yet -- same status EXPLORE_MAX_SESSION_SEC/_MAX_DISTANCE_IN had before
# Workstream D's own hardware runs.
GOTO_MAX_REPLANS = 5             # total replans per goto session, not per-segment
GOTO_MAX_SEC = 900.0             # 15min backstop
GOTO_MAX_PATH_LENGTH_IN = 3000.0   # ~250ft backstop -- a safety cap, not expected reach
# Direct-approach fallback (2026-09-10, operator directive after live testing): A* can refuse to
# plan at all from a tight/cluttered start position (PLAN_START_REPAIR_MAX_CM finds no nearby
# free cell -- confirmed live in a small sandbox corner) even though the destination itself is
# perfectly reachable. Rather than give up outright, goto falls back to turning toward the tag's
# standoff point and driving there directly in bounded steps, safety-gated the same as any other
# drive segment (robotDriveDistance's safety=True) -- it bypasses the occupancy grid, not the live
# proximity/overhead gates. Mirrors RELOC_FIX_APPROACH_MAX_STEP_CM's shape (behaviors/localize.py).
GOTO_DIRECT_FALLBACK_MAX_STEP_CM = 100.0   # cap on any single blind drive step
GOTO_DIRECT_FALLBACK_MAX_ROUNDS = 5        # bounded spin+drive rounds per fallback attempt
GOTO_STANDOFF_ARRIVAL_TOLERANCE_CM = 15.0  # how close counts as "arrived" for the direct approach

# --- robo goto: curved routes + visual final approach (Documentation/plan-archive/GOTO_PATH_PLAN.md, 2026-09-22) ---
# Mostly offline replay/simulation values. The ones live-tuned or measured since are listed in
# Documentation/plan-archive/GOTO_PATH_PLAN.md §8.
# Route costmap (mapping/planner.py::build_route_costmap). Occupied clusters smaller than
# SPECKLE_MIN_CELLS, observed-but-ambiguous cells and small never-seen holes are SOFT (costed,
# not blocking) -- the 2026-09-22 map's only doorway between two rooms was sealed by exactly
# these. Set GOTO_PLAN_SPECKLE_MIN_CELLS = 1 to get back (close to) the old strict costmap.
GOTO_PLAN_SPECKLE_MIN_CELLS = 10
GOTO_PLAN_SPECKLE_COST = 8.0          # per-cell step multiplier add-on for soft cells
GOTO_PLAN_UNKNOWN_HOLE_MAX_CELLS = 20  # never-seen clusters this small are raycast holes, not space
# Inflation for never-seen space. Default = full robot radius (strict, same as walls). A thinner
# margin reopened the 2026-09-22 doorway, but the operator's call was to fix that with a better
# map rather than relax the planner around one noisy map -- knob kept for future tuning only.
GOTO_PLAN_UNKNOWN_INFLATION_CM = PLAN_INFLATION_CM
GOTO_PLAN_CLEARANCE_CM = 25.0         # clearance (beyond inflation) below which cost ramps up
GOTO_PLAN_CLEARANCE_COST = 2.0
# Goal repair: walk out along the tag normal from PLAN_GOAL_STANDOFF_CM to this until a free cell.
GOTO_GOAL_STANDOFF_MAX_CM = 100.0
# Path smoothing (mapping/path_smoothing.py). GOTO_ARC_ENABLE=False = old spin+line execution.
GOTO_ARC_ENABLE = True
GOTO_ARC_MIN_RADIUS_CM = 20.0
GOTO_ARC_MAX_RADIUS_CM = 80.0
GOTO_ARC_MAX_CORNER_TURN_DEG = 120.0   # sharper corners keep an in-place spin
GOTO_START_ARC_MAX_TURN_DEG = 60.0     # bigger initial heading error -> spin in place first (a 100deg/80cm-radius
# start arc swept a ~1.4m loop after an en-route fix in simulation; a pivot is tighter + more predictable)
GOTO_ARC_MIN_EXEC_CM = 8.0             # shorter arcs are driven as a straight chord
# Skid-steer EFFECTIVE track width for arc kinematics. MEASURED 2026-10-14 on hardwood: 29 `robo arc 24 +/-b`
# runs at b = 0.2/0.4/0.6/0.8 with ARC_INNER_TRIM on gave 19.3 +/- 0.6cm (CW 19.5, CCW 19.1), rising from
# ~18.5 at b=0.2 to ~20.5 at b=0.8; goto's corner radii use b ~0.5-0.8. Before the trim, goto's own
# logs fitted ~37: that was CW arcs not delivering their bias, not the width. Rug not measured.
GOTO_ARC_EFFECTIVE_TRACK_WIDTH_CM = 19.5
GOTO_SEGMENT_MAX_HOP_CM = 100.0        # cap per straight drive, same reasoning as EXPLORE_SEGMENT_MAX_HOP_CM
GOTO_WAYPOINT_REACHED_CM = 12.0
# A straight move (or an arc's chord) shorter than this is not driven: under the controller's stop
# margin (PRIMITIVE_DRIVE_STOP_MARGIN_IN, 0.85 in = 2.2 cm at full speed) it completes without the
# robot moving. 2026-11-02: a 0.53 cm leading move was re-planned and "driven" every tick for 15 min.
GOTO_MIN_MOVE_CM = 3.0
# Moves in a row that report success but leave the pose where it was (under GOTO_NO_PROGRESS_CM, no
# turn) before goto replans; counts toward GOTO_MAX_REPLANS, so a robot that cannot move gives up.
GOTO_NO_PROGRESS_MAX_MOVES = 5
GOTO_NO_PROGRESS_CM = 0.5
# Cross-track correction: off the planned leg by more than this -> steer back onto it at a
# look-ahead point (clamped to [MIN, MAX], ~4x the error) instead of re-aiming at the far waypoint.
# Found in simulation: a heading error under the spin deadband is never corrected by re-aiming at a
# waypoint metres away, and the robot slid into a hallway wall.
GOTO_CROSS_TRACK_TOL_CM = 8.0
GOTO_REJOIN_LOOKAHEAD_MIN_CM = 30.0
GOTO_REJOIN_LOOKAHEAD_MAX_CM = 100.0
# En-route relocalization: a pose fix from ANY known tag that moves the pose at least this much
# discards the current route and replans A* from the corrected pose (does not count against
# GOTO_MAX_REPLANS -- it is a correction, not a failure).
GOTO_REPLAN_ON_FIX_MIN_CM = 10.0
GOTO_REPLAN_ON_FIX_MIN_DEG = 5.0
# A leg's first spin smaller than GOTO_SKIP_SPIN_MAX_DEG is skipped when the line after it is at most
# GOTO_SKIP_SPIN_SHORT_LEG_CM long, or when the previous spin went the other way (a pingpong): carpet spins
# can't resolve less than ~15 deg, so chasing a 7 deg error flips the sign every replan and never drives.
GOTO_SKIP_SPIN_MAX_DEG = 8.0   # was 20.0; lowered 2026-10-08 once hardwood spins resolved to a few degrees
GOTO_SKIP_SPIN_SHORT_LEG_CM = 40.0
# Heading errors under this are driven straight (no start arc). Arcs smaller than ~6 deg are 3-10 cm creeps that the
# floor under-delivers (planned -7.7 measured -3.2), so the error never closes and goto re-plans one every tick: jerky.
# Independent of SPIN_COAST_COMP_DEG (it was 6 and coupled to this until 2026-10-08).
GOTO_START_STRAIGHT_TOL_DEG = 6.0
# Visual final approach: once the target tag itself is in camera view and within ENTER_RANGE,
# steer on the camera's measurement instead of the map for the last leg.
GOTO_FINAL_APPROACH_ENABLE = True
GOTO_FINAL_APPROACH_ENTER_RANGE_CM = 180.0
GOTO_FINAL_APPROACH_PEEK_FOV_DEG = 25.0     # only peek when the tag should be this close to dead ahead
GOTO_FINAL_APPROACH_MAX_ROUNDS = 6
GOTO_FINAL_APPROACH_MAX_ATTEMPTS = 2
GOTO_FINAL_APPROACH_MAX_STEP_CM = 60.0
GOTO_FINAL_APPROACH_RANGE_TOL_CM = 6.0
GOTO_FINAL_APPROACH_RECENTER_DEG = 25.0     # re-center the tag with a spin before a step if beyond this
GOTO_FINAL_APPROACH_NORMAL_MAX_DEG = 75.0   # tag normal this far off "toward robot" is not trusted
GOTO_FINAL_APPROACH_SPEED = 0.6
# Inside this range of the standoff point the final approach pivots + drives straight + pivots
# instead of arcing: a tight close-range arc swings the camera off the tag (found in simulation).
GOTO_FINAL_APPROACH_PIVOT_CM = 50.0
# Already this close to the nominal standoff when the map route can't be (re)planned (typical:
# the robot is right at the wall-mounted tag, inside the wall's inflation) -> count as arrived.
GOTO_ARRIVED_NEAR_STANDOFF_CM = 25.0
# Each safety stop leaves a virtual obstacle this far ahead of the stop pose, this big, in goto's
# own route costmap for the rest of the session -- so a replan can never send the robot straight
# back into whatever stopped it (simulation: a doorway jamb the hazard sweep didn't mark produced
# five identical replans into it).
GOTO_STOP_MARK_AHEAD_CM = 15.0
GOTO_STOP_MARK_RADIUS_CM = 10.0

# Security mode settings; also the return-to-home destination (Workstream G) -- operator decision
# 2026-09-10, changed from 1.
HOME_TAG_ID = 0
HOME_TAG_FAMILY = "tag36h11"

# AprilTag follow/approach (behaviors/common.py::followAprilTag) -- "close enough" is measured as
# the tag's on-screen bounding diameter in pixels, not a real distance. Was a bare 300.0 literal.
#
# Lowered to 220.0 on 2026-08-09 after a live-hardware overshoot: the general-purpose proximity
# safety gate (PROXIMITY_*_STOP threshold, ~11.99 cm) tripped BEFORE this vision-based check ever
# fired, because 300 put the "success" point too close to a nearby surface -- backing the robot up
# and turning it away mid-approach, which looked exactly like losing the tag. One data point from
# that run (diameter=162.1 at a measured ~21.6 cm of clearance) gives a rough diameter*distance
# proportionality (pinhole-camera diameter ~ 1/distance) suggesting 300 corresponds to only ~12 cm
# of clearance -- right at the proximity stop threshold, which is why the two kept racing. 220 is
# the same estimate re-solved for ~16 cm of clearance, i.e. real margin above the stop threshold,
# but it is a rough single-point estimate, NOT calibrated across tag distance/angle -- confirm on
# hardware that the approach now stops on ITS OWN check before the proximity gate ever fires, and
# retune from there if it stops too early or still races the safety gate.
APRILTAG_SUCCESS_DIAMETER_PX = 220.0
# Detector threads (dt_apriltags nthreads). One frame on robot2's Pi 5, full resolution, no decimation:
# 640x400 19 ms at 1 thread, 14 at 2; 1280x800 76 ms at 1, 55 at 2, 51 at 4.
APRILTAG_NTHREADS = 1

# Speed ramp for the same approach, rescaled 2026-08-09 alongside the success-diameter change above.
# The three thresholds below were originally 160/220/260 -- tuned as three deceleration steps before
# a success line at 300. Simply lowering success_diameter to 220 without rescaling these left only
# the FIRST step (0.85 at d>=160) reachable, since `d >= success_diameter` returns before the code
# ever reaches the 220/260 checks -- an unreachable-code bug, not a tuning choice, and it reproduced
# the same overshoot in miniature: one hardware run jumped diameter 165.9 -> 236.7 (past the 220
# line) in a single sample at the old ramp's now-only-reachable 0.85 speed, because nothing slowed
# it down further between "detected, still approaching" and "close enough, stop".
#
# These four steps are a rescaled AND intentionally more conservative estimate, not just a
# proportional rescale of the old three -- there is a fourth, slower final step specifically because
# the vision process only publishes a fresh reading every ~100 ms (~10 Hz): the robot cannot react
# faster than that, so a jump-past-the-line like the one above is possible at ANY speed if the
# closing rate covers more than one threshold's worth of diameter within one sample period. Slowing
# the final stretch is what buys the sampled control loop more chances to catch "close enough" before
# a single sample overshoots the line, rather than trying to outrun the sample-and-hold delay itself.
#
# UNVALIDATED past this reasoning -- confirm on hardware whether this still overshoots, and if so
# slow the final step further and/or push APRILTAG_APPROACH_SPEED_FINAL_DIAMETER_PX further back.
APRILTAG_APPROACH_SPEED_FAR = 1.00
APRILTAG_APPROACH_SPEED_NEAR = 0.75
APRILTAG_APPROACH_SPEED_NEAR_DIAMETER_PX = 120.0
APRILTAG_APPROACH_SPEED_CLOSER = 0.55
APRILTAG_APPROACH_SPEED_CLOSER_DIAMETER_PX = 160.0
APRILTAG_APPROACH_SPEED_FINAL = 0.35
APRILTAG_APPROACH_SPEED_FINAL_DIAMETER_PX = 190.0

# Dock (behaviors/dock.py): `robo dock` (goto to the dock, then the approach), `robo dock --here` (the approach
# only), `robo undock`, and `robo dock --check` (the pose, no motion). The dock is
# a straight platform ending at the charger with a small tag on the wall centred on it. Straight drives and
# in-place spins only, each followed by a stationary tag fix: onto the dock line out in the room, then short
# steps with small corrective turns, then straight on with no turns at all. Distances are the spin centre's,
# along the dock line from the docked pose.
DOCK_TAG_ID = 5
DOCK_TAG_SIZE_CM = 6.0               # outer black square
# The docked pose in the dock frame (origin at the tag, +x out of the wall, +y to the right of a robot facing
# the wall; heading + = CCW off square-on). Installation calibration: set from `robo dock --check` with the
# robot docked by hand, in config_local.py.
DOCK_DOCKED_X_CM = 28.0
DOCK_DOCKED_Y_CM = 0.0
DOCK_DOCKED_HEADING_DEG = 0.0
DOCK_PLATFORM_CM = 50.8              # travel from where the nose reaches the platform to docked (20 in)
DOCK_STEP_START_CM = 65.0            # stepping zone: from here in, short steps with small corrective turns (long
                                     # drives end on the carpet: the base's edge knocks a long drive sideways)...
DOCK_STEP_ZONE_SLACK_CM = 5.0        # ...(a fix this far beyond it still counts as in it)...
DOCK_STRAIGHT_FROM_CM = 20.0         # ...to here; straight on from here, no turns
DOCK_STEP_CM = 6.0                   # one step's straight drive
DOCK_STEP_AIM_GAIN = 3.0             # a step aims this many deg toward the line per cm of lateral miss...
DOCK_STEP_MAX_AIM_DEG = 10.0         # ...at most this far off the line's heading...
DOCK_STEP_AIM_TAPER_DEG_PER_CM = 0.5  # ...and at most this per cm still to go to the straight-in point...
DOCK_STEP_MAX_TURN_DEG = 10.0        # ...turning at most this much per step
DOCK_STEP_MAX_LATERAL_CM = 5.0       # further off than this in the zone: go around: turn away, drive out...
DOCK_GO_AROUND_OUT_CM = 30.0         # ...to this far beyond its edge on the line, turn back and step in again
DOCK_MAX_GO_AROUNDS = 3              # go-arounds (also from the straight-in point, off the line) before giving up
# A fix that calls for a go-around is taken again from the same stop first; only a second fix that still calls for
# one turns the robot around (one noisy fix, mostly the dock axis settling, jumps the lateral 6-10 cm).
DOCK_FAR_MAX_LATERAL_CM = 10.0       # beyond the stepping zone: within this of the line, square and drive in along it
#                                      (the far tag normal is good to ~10 deg; the steps correct a few cm)
DOCK_FINAL_LATERAL_TOL_CM = 2.0      # straight on at DOCK_STRAIGHT_FROM_CM only within these of the line
DOCK_FINAL_HEADING_TOL_DEG = 3.0
DOCK_ALIGN_HEADING_TOL_DEG = 5.0     # out in the room: square enough to drive along the line (operator: +-5 deg)
DOCK_RUN_CM = 30.0                   # off the line out in the room: rejoin it up to this far past the zone's edge...
DOCK_INTERCEPT_MAX_DEG = 60.0        # ...crossing at no more than this to it
DOCK_MAX_MOVES = 20                  # moves (steps, spins, drives) before "I could not line up"
DOCK_SPIN_TOL_DEG = 1.5              # spins re-spin on the IMU until this close (small spins land +-1.5 deg)...
DOCK_SPIN_TRIES = 3                  # ...this many spins at most
DOCK_MOVE_SPEED = 0.6                # straight moves (MOTION_MIN_SPEED floor)
DOCK_FINAL_SPEED = 0.5               # straight leg onto the dock
DOCK_FINAL_HEADING_GAIN = 0.02       # duty differential per degree of heading error on the straight leg...
DOCK_FINAL_MAX_DIFF = 0.04           # ...capped: a trim, never a turn
DOCK_STOP_AT_CM = -2.5               # brake here along the line: past the calibrated docked pose, onto the electrodes
                                     # (operator: it stopped about an inch short)
DOCK_CONTACT_X_CM = 4.0              # a stall within this of docked is the charger, not a fault
DOCK_FINAL_OVERRUN_CM = 3.0          # straight leg's encoder limit: the tag's distance plus this
DOCK_MEASURE_FRAMES = 10             # a fix: the median of this many frames, robot still...
DOCK_HEAD_SETTLE_SEC = 0.3           # ...taken this long after the head last moved
DOCK_HEAD_STEP_DEG = 3.0             # pan servo step per tick toward the tag (servoMove blocks ~20 ms per degree)
DOCK_ACQUIRE_SEC = 3.0               # no tag this long at a stop -> turn in place and look again...
DOCK_SEARCH_STEP_DEG = 30.0          # ...this far, a full turn at most
# On the platform (within DOCK_PLATFORM_CM) the robot never turns to search: the head sweeps these offsets from
# where the tag should be, DOCK_ACQUIRE_SEC each, then the dock ends with "I can't see the dock".
DOCK_PLATFORM_SWEEP_DEG = (15.0, -15.0, 30.0, -30.0)
DOCK_HEAD_REACH_DEG = 60.0           # the map puts the tag further off the nose than this: turn to face it
DOCK_AXIS_MAX_RANGE_CM = 70.0        # the dock axis comes from frames this close (6 cm tag: ~1.6 deg at 45-65 cm;
                                     # beyond ~65, ten degrees and flips); farther ones only until there are some
DOCK_AXIS_OUTLIER_DEG = 10.0         # a close frame's axis sample this far off the estimate is dropped (pose flip)
DOCK_AXIS_MEMORY_SEC = 900.0         # a docked view's axis (undock, end of a dock) seeds the next dock this long
DOCK_UNDOCK_CM = 50.8                # robo undock: straight back this far (20 in), then turn around
DOCK_UNDOCK_SLACK_CM = 10.0          # robo undock refuses unless within this of the platform
DOCK_CMD_TTL_SEC = 0.4               # straight leg motor deadman: the loop re-sends every ~30 ms
DOCK_IMU_MISSING_SEC = 1.0           # no IMU heading this long ends the run (a missing tick just waits)
DOCK_CHECK_FRAMES = 10               # `robo dock --check` takes the median of this many frames
DOCK_GOTO_STANDOFF_CM = 110.0        # robo dock: goto ends this far out along the tag's map normal, off the platform...
DOCK_GOTO_STANDOFF_MAX_CM = 130.0    # ...or at the first free map cell beyond it, out to this
DOCK_GOTO_SKIP_CM = 120.0            # the map puts the robot this close in front of the tag: no goto, dock from here

SECURITY_FACE_ALERT_COOLDOWN_SEC = 60
SECURITY_FACE_CHECK_EVERY_LOOPS = 4
SECURITY_ALERT_DIR = "alerts"
SECURITY_ALERT_HOOK = "tools/security_alert_hook.sh"
# The hook posts each alert's JPEG to this ntfy server, so the app's notification shows the picture.
# The topic (NTFY_TOPIC) and an optional access token (NTFY_TOKEN) come from the service environment
# (a robot.service drop-in, Documentation/SETUP.md); with no topic set nothing is sent. Dog-only alerts
# and alerts where every face in view is recognised are saved but not sent.
NTFY_SERVER = "https://ntfy.sh"
SECURITY_OBJECT_CHECK_EVERY_LOOPS = 6
# Reacting to a person (behaviors/security_watch.py): every detector frame is watched, including those
# taken during the patrol's blocking backup/turn moves; after the move the robot turns to face the newest
# sighting and holds there, patrolling again once nobody has been seen for SECURITY_HOLD_LOST_SEC. A
# sighting within SECURITY_FACE_TOLERANCE_DEG of straight ahead needs no turn. The alert cooldown above
# applies to the speech, snapshot and notification only, not to this. A hold lasts at most
# SECURITY_HOLD_MAX_SEC, then sightings are ignored for SECURITY_HOLD_REST_SEC of patrol, so furniture the
# detector keeps calling a person (stationary exercise equipment in the test room) cannot park it for good.
SECURITY_WATCH_POLL_SEC = 0.05
SECURITY_FACE_TOLERANCE_DEG = 10.0
SECURITY_HOLD_LOST_SEC = 5.0
SECURITY_HOLD_MAX_SEC = 30.0
SECURITY_HOLD_REST_SEC = 30.0
# Detector score bars, one per label, applied ONCE in vision/persondetect.detect_targets: a detection below
# its bar is dropped there, so the stream's orange boxes, the person map, security, halloween and follow-me all
# see exactly the same people (operator, 2026-10-28: a box drawn at 0.58 that follow-me ignored read as a bug).
# The bars depend on the model (PERSON_DETECT_MODEL below), so they are set per model here and resolved into
# DETECT_MIN_SCORES / PERSON_MIN_SCORE / DOG_MIN_SCORE after config_local.py is applied (end of this file).
# SSD person 0.50 (operator, 2026-10-28; 0.62 for a day): SSD MobileNet scores come in steps (0.50, 0.58, 0.66,
# ...), so the lowest step counts. It replaced the old per-consumer bars: security 0.40, the 0.45 stream/person-map
# floor, and halloween/follow-me's 0.62 to start a chase / 0.55 to keep one. Known cost: a couch filling the frame
# scored 0.58 (2026-10-21), which halloween/follow-me will chase; with several people in view they follow the
# highest score (behaviors/person_chase.pick_target).
# YOLOX person 0.70: on 103 robot2 frames, scored on the Coral (2026-11-05: one person at 1-6 m standing, sitting,
# side-on, from behind, walking, cut off at the frame edge; an exercise bike with a towel, a couch, cluttered
# shelves and a desk chair) every person frame scored >= 0.82 and every person-free frame <= 0.63 (the towel-draped
# bike at 2 m; 0.60 let it through live). The SSD's scores overlap: people from 0.12, the bike up to 0.84; at 0.50
# it missed 5 of the 73 person frames and took the bike for a person in 5 of 30. YOLOX dog: the person bar (no dog
# frames yet).
# YOLOX objects (household classes, OBJECT_MIN_SCORE otherwise), on those frames plus 8 live ones, on the CPU:
# couch 20 of 20 boxes right at >= 0.5 (0.64-0.91); chair 19 of 23 right at >= 0.6, against 20 of 30 at 0.5 (the
# wrong ones are couch sections and an ottoman); tv 0 of 6 right at >= 0.5 (a laptop and a box on a shelf; the real
# TV was missed), so its bar keeps it off the stream.
DETECT_MIN_SCORES_BY_MODEL = {
    "ssd": {"person": 0.50, "dog": 0.55},
    "yolox": {"person": 0.70, "dog": 0.70, "chair": 0.60, "tv": 0.80},
}

# Person/object detection model (vision/persondetect.py), on the Coral or CPU per PERSON_DETECT_ACCEL below:
#   "ssd":   SSD MobileNet v2 COCO, the frame squeezed to 300x300; ~13 ms a frame on the Coral (robot2).
#   "yolox": the default. YOLOX-Tiny at 256x416, the frame letterboxed (no squeeze); ~23 ms a frame on the Coral,
#            all of it on the Edge TPU. Higher recall on people sitting or far away, and its people and
#            look-alikes score apart (DETECT_MIN_SCORES_BY_MODEL above).
# Overridable per-machine via config_local.py, or for one run via env var PERSON_DETECT_MODEL.
PERSON_DETECT_MODEL_SSD = "ssd"
PERSON_DETECT_MODEL_YOLOX = "yolox"
PERSON_DETECT_MODEL = (os.environ.get("PERSON_DETECT_MODEL") or PERSON_DETECT_MODEL_YOLOX).strip().lower()

# Person/object detector backend (vision/persondetect.py, used by security and halloween). AUTO
# runs it on a Coral USB Edge TPU when one is plugged in and its driver loads, on the CPU otherwise.
# Unplugging it mid-run aborts the vision process; the supervisor restarts it on the CPU (~20 s with
# no vision). CPU never touches the Coral. Measured
# 2026-10-16, one frame: Pi 4 CPU 155 ms vs Coral 13.4 ms; Pi 5 CPU 74 ms vs Coral 11.1 ms. The
# Coral must be on a blue USB 3 port (31.5 ms on USB 2). Setup: Documentation/SETUP.md. Overridable per-machine
# via config_local.py, or for one run via env var PERSON_DETECT_ACCEL.
PERSON_DETECT_ACCEL_AUTO = "AUTO"
PERSON_DETECT_ACCEL_CPU = "CPU"
PERSON_DETECT_ACCEL = os.environ.get("PERSON_DETECT_ACCEL", "").strip().upper() or PERSON_DETECT_ACCEL_AUTO

# Face FINDING backend (vision/facedetect.py: security, follow-face). AUTO finds faces with an SSD face
# model on the Coral when one is present (full frame + overlapping 320x240 tiles), dlib HOG otherwise;
# CPU always uses HOG, exactly as before the Coral. Recognition (who it is): FACE_RECOG_ACCEL below.
# Measured robot1 2026-10-16, one 640x480 frame: HOG 560 ms; Coral one pass 11 ms (4 tiles 42 ms).
# Env var override like the person one.
FACE_DETECT_ACCEL_AUTO = "AUTO"
FACE_DETECT_ACCEL_CPU = "CPU"
FACE_DETECT_ACCEL = os.environ.get("FACE_DETECT_ACCEL", "").strip().upper() or FACE_DETECT_ACCEL_AUTO
# Face-finding model on the Coral (vision/facedetect.py; without a Coral it is dlib HOG either way):
#   "ssd":   SSD MobileNet v2 face at 320x320 on the whole frame plus overlapping tiles (13 calls at 640x400,
#            ~118 ms a frame on robot2); recognition aligns the face with dlib's 5-point landmarks.
#   "yunet": the default. YuNet on the whole 640x400 frame in one call (~10 ms); recognition aligns with dlib's
#            landmarks in its box. On robot2 frames (2026-11-05) it found the face at 4 m (about 25 px wide in the
#            detector image) in 5 of 5 frames where the tiled SSD found it in 1; neither finds a ~17 px face at
#            6 m; neither fired on 30 person-free frames. A face reclined on a couch: YuNet 1 of 3 frames, SSD 3.
# Overridable per-machine via config_local.py, or for one run via env var FACE_DETECT_MODEL.
FACE_DETECT_MODEL_SSD = "ssd"
FACE_DETECT_MODEL_YUNET = "yunet"
FACE_DETECT_MODEL = (os.environ.get("FACE_DETECT_MODEL") or FACE_DETECT_MODEL_YUNET).strip().lower()
# Face-model score to count as a face (either model). SSD: person_a's face in a tile scored 0.92; the same face
# at full-frame scale 0.31 (too small), the next-best non-face candidate 0.01. YuNet: faces 0.80-0.91 on robot2,
# person-free frames 0.
FACE_DETECT_MIN_SCORE = 0.5

# Face RECOGNITION (who it is). AUTO: when faces are found on the Coral, a MobileFaceNet (InsightFace
# w600k_mbf, int8) recognizes them on the Coral too, against face_embeddings.pickle; otherwise dlib +
# encodings.pickle exactly as before. CPU always uses dlib. Both built by tools/train_model.py.
# robot1 2026-10-16, the 57 training photos leave-one-out: Coral 7.6 ms per face vs dlib 535 ms, both
# 57/57 by nearest match, equal-error rate 0.4% vs dlib's 1.5%. Env var override like the others.
FACE_RECOG_ACCEL_AUTO = "AUTO"
FACE_RECOG_ACCEL_CPU = "CPU"
FACE_RECOG_ACCEL = os.environ.get("FACE_RECOG_ACCEL", "").strip().upper() or FACE_RECOG_ACCEL_AUTO

# Coral USB recovery (vision/edgetpu.py). A hung Coral can stay enumerated while every delegate load
# fails, and a USB port reset makes it stop answering altogether; only cutting its power clears it. When
# the load fails, the vision process runs `sudo -n uhubctl -l CORAL_USB_POWER_HUB -a cycle` and retries
# once. A Pi 4's four USB ports share one power switch, behind the VL805's USB 2 hub ("1-1"), so this
# also drops the USB audio devices for a few seconds. `sudo uhubctl` lists the hubs that can switch power.
# At most one power cycle per CORAL_POWER_CYCLE_COOLDOWN_S. CORAL_EXPECTED = True (config_local, on a
# robot with a Coral) also power-cycles when no Coral is on USB at all. Setup: Documentation/SETUP.md.
CORAL_USB_POWER_CYCLE = True
CORAL_USB_POWER_HUB = "1-1"
CORAL_POWER_CYCLE_COOLDOWN_S = 600.0
CORAL_EXPECTED = False
# Cosine distance at or under which an enrolled embedding votes for its person (most votes wins, no
# votes -> "Unknown"). Wrong names are worse than "Unknown", so this is tight. Training photos: the
# closest pair of DIFFERENT people was 0.596. Small faces across a room (live, 2026-10-16) score
# 0.57-0.83 even for the right person, and loosening to 0.75-0.80 to name them also named a
# not-enrolled person 16-28% of the time; 0.60 with low-res enrollment (facedetect.ENROLL_LOWRES_PX)
# named none. Debug-level "face recognizer:" log lines show each face's closest distances.
FACE_RECOG_MAX_DIST = 0.60
# Follow-face locks onto the first face it sees (the largest, if several) and follows only that face
# (behaviors/face_lock.py), by its Coral embedding; nobody needs to be enrolled. A face matches at or
# under FACE_LOCK_MATCH_DIST (the closest pair of DIFFERENT people above is 0.596). The only face in
# view, with the locked face matched in the last FACE_LOCK_TRACK_SEC, matches up to
# FACE_LOCK_TRACK_DIST, or with no embedding (cut off by the frame edge): small faces across a room
# score up to ~0.83 for the right person. Unmatched for FACE_LOCK_LOST_SEC (spin-searching), the
# lock is released and the next face seen is locked. Firm matches move a running-mean template by
# FACE_LOCK_TEMPLATE_ALPHA; the seed embedding is always kept beside it.
FACE_LOCK_MATCH_DIST = 0.60
FACE_LOCK_TRACK_DIST = 0.85
FACE_LOCK_TRACK_SEC = 2.0
FACE_LOCK_LOST_SEC = 12.0
FACE_LOCK_TEMPLATE_ALPHA = 0.2
# Follow-face drives with follow-me's steering and distances (FOLLOW_*, behaviors/person_chase.plan_drive).
# Range to a face: the 8x8 zones under its box, else its box width, taking a Coral face box (forehead
# and hair included) as FACE_BOX_WIDTH_CM wide -- a first guess, not measured. Searching, it spins
# FACE_FOLLOW_SEARCH_STEP_DEG toward where the face was last seen, then looks FOLLOW_SEARCH_DWELL_SEC.
FACE_BOX_WIDTH_CM = 20.0
FACE_FOLLOW_SEARCH_STEP_DEG = 30.0

# Halloween mode (behaviors/halloween.py, `robo halloween`): roams like security, and once it sees a
# person turns to face the nearest one and drives at them, holding still once the 8x8 sees them within
# HALLOWEEN_APPROACH_STOP_DISTANCE_CM. The head stays at CAM_HOME_TILT_DEG. A new sighting plays the
# announce clip and starts the ghost loop, which keeps playing while it drives. After
# HALLOWEEN_PARK_AFTER_SEC with nobody seen it parks (stops, sound off, still watching) until the next
# sighting. Only STOP exits.
# The sound is synthesized by tools/make_halloween_sound.py; point HALLOWEEN_SOUND_FILE at any
# WAV paplay can play to swap it (relative paths resolve against the repo root).
HALLOWEEN_SOUND_FILE = "sounds/halloween_ghost.wav"
HALLOWEEN_SOUND_VOLUME = 1.0   # paplay --volume as a fraction of 1.0, same scale as PIPER_PLAYBACK_VOLUME
HALLOWEEN_PARK_AFTER_SEC = 60.0
# How long after the last sighting it still counts as chasing that person: the 8x8 hold below stays
# armed, and a hold outlasts a detector dropout up close, for this long.
HALLOWEEN_CHASE_MEMORY_SEC = 10.0
# Person score bar: PERSON_MIN_SCORE (shared with every consumer). Up close, a person the detector drops is
# still held for HALLOWEEN_CHASE_MEMORY_SEC by the 8x8.
# Chase steering: a person more than this far off the optical axis gets a stop-and-turn to face them
# (the camera's half field of view is ~25 deg); inside it the robot drives straight at them.
HALLOWEEN_APPROACH_CENTER_TOL_DEG = 8.0
# Chase steering since 2026-10-27: the same continuous steering as follow-me (behaviors/person_chase.py,
# FOLLOW_* gains), not stop-and-turn, so HALLOWEEN_APPROACH_CENTER_TOL_DEG above is no longer used by the
# chase. It stops HALLOWEEN_CHASE_STOP_CM from the person (range from the camera; the 8x8 hold below is
# the backstop) and drives again once they are past HALLOWEEN_CHASE_RESUME_CM. Top speed is capped at
# HALLOWEEN_CHASE_MAX_SPEED, the roam speed (SCAN_FORWARD_SPEED), not follow-me's full PWM: the costume
# is top-heavy and has nearly tipped (AGENTS.md safety state).
HALLOWEEN_CHASE_STOP_CM = 60.0
HALLOWEEN_CHASE_RESUME_CM = 85.0
HALLOWEEN_CHASE_MAX_SPEED = 0.8
# "Reached them": at least HALLOWEEN_APPROACH_MIN_ZONES 8x8 zones within this distance ahead, inside
# +-HALLOWEEN_APPROACH_HALF_WIDTH_CM and the SCAN_OVERHEAD_* height band (legs, ~19 cm up at this
# range). The 8x8 projection measures from the SPIN CENTRE, 5.5 in behind the tread fronts, so this is
# that offset plus HALLOWEEN_APPROACH_GAP_CM of daylight between the treads and the shins; toes stick
# out ~15-20 cm past the shins. 25 cm from the spin centre (11 cm of gap) drove onto feet 2026-10-21.
HALLOWEEN_APPROACH_GAP_CM = 30.0
HALLOWEEN_APPROACH_STOP_DISTANCE_CM = 5.5 * 2.54 + HALLOWEEN_APPROACH_GAP_CM
# The patrol's 8x8 stop-and-turn reach in this mode, in place of SCAN_OVERHEAD_STOP_DISTANCE_CM (28,
# ~14 cm in front of the treads): ~21 cm of clearance, operator request 2026-10-21. Same spin-centre
# units. Must stay below HALLOWEEN_APPROACH_STOP_DISTANCE_CM, or a person ahead trips this backup-and-
# turn before the hold. The floor pair's SCAN_STOP_DISTANCE_IN and the motion controller's own
# SCAN_OVERHEAD_STOP_DISTANCE_CM backstop are unchanged.
HALLOWEEN_OBSTACLE_STOP_DISTANCE_CM = 35.0
# A chase that loses the person drives on toward where they were last seen: their last range, at most this.
HALLOWEEN_BLIND_CHASE_CM = 150.0
# Never under anything: the ghost costume's bar tops out at HALLOWEEN_ROBOT_HEIGHT_CM (operator,
# 2026-10-21). An OVERHANG is 8x8 hits between SCAN_OVERHEAD_MAX_HEIGHT_CM and that height, within
# +-HALLOWEEN_OVERHANG_HALF_WIDTH_CM, with nothing at body height within HALLOWEEN_OVERHANG_LOW_GAP_CM of
# the same range (open space underneath; a wall or a person fills both). The 8x8 (33 cm up, top row
# ~20 deg above level) sees a 75 cm table edge only from ~1.2 m and 120 cm only from ~2.5 m (computed
# with zone_to_robot_xyz at home tilt), so the reach is long, and points are remembered in the map
# frame and still avoided within HALLOWEEN_OVERHANG_MEMORY_REACH_CM once they are above its view.
# All distances from the spin centre.
# Roaming turns away; chasing stops and waits. After HALLOWEEN_OVERHANG_MAX_TURNS turns in a row with
# no clear heading it parks. Blind spot: an overhang never seen from far enough away (e.g. first seen
# after a turn right next to it) is not caught.
HALLOWEEN_ROBOT_HEIGHT_CM = 125.0   # ~120 cm measured + margin
HALLOWEEN_OVERHANG_REACH_CM = 260.0
HALLOWEEN_OVERHANG_MEMORY_REACH_CM = 100.0
HALLOWEEN_OVERHANG_HALF_WIDTH_CM = 20.0
HALLOWEEN_OVERHANG_LOW_GAP_CM = 20.0
HALLOWEEN_OVERHANG_MEMORY_SEC = 600.0
HALLOWEEN_OVERHANG_MAX_TURNS = 4
HALLOWEEN_APPROACH_HALF_WIDTH_CM = 20.0
HALLOWEEN_APPROACH_MIN_ZONES = 2
# An announce clip on every NEW appearance: a person seen after HALLOWEEN_REAPPEAR_GAP_SEC with
# nobody in view (so one detector dropout on someone standing there is not a new person), at most
# once per HALLOWEEN_ANNOUNCE_COOLDOWN_SEC.
HALLOWEEN_REAPPEAR_GAP_SEC = 2.0
HALLOWEEN_ANNOUNCE_COOLDOWN_SEC = 10.0
# The line is a pre-rendered clip (operator-picked take), not live TTS: gpt-4o-mini-tts follows
# tone instructions unevenly per take and speak() caches the first one, so live it often came out
# flat. Rendered with OPENAI_TTS_MODEL, voice "cedar", the same output gain, and instructions
# "Scary, menacing ghost. Shout a sudden loud BOO to make people jump, then deep, slow, sinister
# whisper-growl for the rest, drawn out and echoing. Like a horror movie haunting."
# No longer in the rotation below (operator 2026-10-21); kept as the fallback for a missing rotation clip.
# Missing file -> plain speak(HALLOWEEN_ANNOUNCE_TEXT).
HALLOWEEN_ANNOUNCE_CLIP = "sounds/halloween_boo_i_am_a_ghost.wav"
HALLOWEEN_ANNOUNCE_TEXT = "Boo! I am a ghost!"
# The announce clips, played in turn, one per announcement (operator-supplied 2026-10-21). Levelled to
# ~-20 dB mean like the boo clip (scary_human -6.6 dB, boo_youre_scared -3.3 dB; ridiculous as given).
# Add a clip by appending its path; a missing one plays HALLOWEEN_ANNOUNCE_CLIP instead.
HALLOWEEN_ANNOUNCE_CLIPS = (
    "sounds/halloween_scary_human.wav",
    "sounds/halloween_ridiculous.wav",
    "sounds/halloween_boo_youre_scared.wav",
)
# Ignore vision-process detections older than this, so a stalled vision process reads as
# "nobody here" (goes back to roaming) rather than replaying its last person forever.
HALLOWEEN_DETECTION_MAX_AGE_SEC = 1.5

# --- follow me / come to me (behaviors/follow_me.py; robo follow-me, robo come-here) ---
# Person score bar: PERSON_MIN_SCORE, applied in the vision process (same people the stream boxes).
# All distances are from the spin centre (5.5 in behind the tread fronts). First-pass values,
# 2026-10-27, not yet tuned on hardware.
FOLLOW_MAX_SPEED = 1.0              # full PWM when far: the point is to keep up
FOLLOW_MIN_DRIVE_SPEED = 0.75       # duty just past the stop distance; 0.6 felt slow (operator, 2026-10-27)
FOLLOW_UNRANGED_SPEED = 0.6         # range unknown (feet out of frame, 8x8 blank): cautious
FOLLOW_DISTANCE_CM = 100.0          # follow: stop this far from the person...
FOLLOW_RESUME_CM = 125.0            # ...and wait until they are this far before driving again
FOLLOW_FULL_SPEED_RANGE_CM = 150.0  # full speed at and beyond this range (was 220; homes are small)
COME_ARRIVE_CM = 75.0               # come-to-me: arrived (stop, say so, idle) inside this range...
COME_ARRIVE_BEARING_DEG = 10.0      # ...once facing them within this
COME_TIMEOUT_SEC = 90.0             # come-to-me gives up after this long in total
# Steering: inside FOLLOW_SPIN_ENTER_DEG it drives a differential (inside track slower by
# FOLLOW_STEER_GAIN at FOLLOW_STEER_FULL_DEG off-axis); beyond it, spins in place until within
# FOLLOW_SPIN_EXIT_DEG. Held still, it re-faces the person beyond FOLLOW_FACE_DEADBAND_DEG.
# The camera's half field of view is ~29 deg (OV9281 at 640x400).
FOLLOW_STEER_FULL_DEG = 20.0
FOLLOW_STEER_GAIN = 0.8
FOLLOW_SPIN_ENTER_DEG = 18.0
FOLLOW_SPIN_EXIT_DEG = 6.0
FOLLOW_FACE_DEADBAND_DEG = 10.0
FOLLOW_SPIN_SPEED = 0.7             # VELOCITY_RAMP_SPIN_MIN_SPEED is 0.6; kept low so frame lag overshoots less
FOLLOW_LOST_SEC = 0.8               # nobody in view this long -> stop and search
FOLLOW_DETECTION_MAX_AGE_SEC = 0.5  # older vision results read as "nobody" (stalled vision -> stop)
FOLLOW_CMD_TTL_SEC = 0.5            # motor deadman: the loop re-sends every ~30 ms
# Search: look FOLLOW_SEARCH_DWELL_SEC at a post-spin frame, then spin FOLLOW_SEARCH_STEP_DEG (under the
# ~59 deg field of view, so views overlap), up to FOLLOW_SEARCH_MAX_DEG, then give up to idle.
FOLLOW_SEARCH_DWELL_SEC = 0.6
FOLLOW_SEARCH_STEP_DEG = 40.0
FOLLOW_SEARCH_MAX_DEG = 360.0
# Forward demand for FOLLOW_STALL_SEC with under FOLLOW_STALL_MIN_IN of travel -> stuck, give up to idle.
FOLLOW_STALL_SEC = 2.0
FOLLOW_STALL_MIN_IN = 0.5
# Obstacles while following (behaviors/person_chase.obstacle_plan), from the 8x8 hold's own hits (halloween's
# _close_ahead: within HALLOWEEN_APPROACH_STOP_DISTANCE_CM ahead, +-HALLOWEEN_APPROACH_HALF_WIDTH_CM, body
# height). 2026-10-28: a hallway wall ~1 in off the right side sat inside that +-20 cm strip and held follow-me
# still for 15 s with the operator 2-3 m down a clear hallway. Hits nearer than the person's range minus
# FOLLOW_AVOID_PERSON_MARGIN_CM are not the person; of those, ones inside +-FOLLOW_AVOID_BODY_HALF_WIDTH_CM are
# in the robot's path, the rest beside it. Beside only (one side) -> keep going at no more than FOLLOW_AVOID_SPEED,
# never steering toward that side (and not away from it either: turning swings the rear toward a wall right
# beside it, ~3 cm for 15 deg here). In the path with one side free -> arc that way (tracks
# FOLLOW_AVOID_ARC_OUTER / _INNER), or spin that way once nearer than FOLLOW_AVOID_MIN_X_CM. Both sides taken,
# or the hits may be the person -> hold, as before (saying "Something is in my way" once when it is not them).
# Distances from the spin centre (5.5 in behind the tread fronts). First pass, not tuned on hardware. Follow-me,
# come-here AND halloween's chase (person_chase.plan_drive, one code path for all three).
FOLLOW_AVOID_BODY_HALF_WIDTH_CM = ROBOT_WIDTH_CM / 2.0 + 2.0
FOLLOW_AVOID_PERSON_MARGIN_CM = 30.0
FOLLOW_AVOID_SPEED = 0.6
FOLLOW_AVOID_ARC_OUTER = 0.6
FOLLOW_AVOID_ARC_INNER = 0.15
FOLLOW_AVOID_MIN_X_CM = 28.0      # ~14 cm in front of the treads
# Person lock (behaviors/person_chase.select_person; follow-me, come-here and halloween's chase). First pass,
# 2026-10-28, not yet tuned on hardware. Acquire: the highest score (ties: largest box). While locked (seen within
# FOLLOW_LOST_SEC) only a person inside the gate around the predicted spot counts, even if someone else scores
# higher: the bearing gate is in ROOM terms (robot heading from the IMU), so the robot's own turning does not
# move it, and widens with time since the last sighting. Inside the gate the lowest cost wins: squared bearing
# and range error over their gates (range is a cost only, never a gate: the floor/8x8 range jumps on a single
# frame) plus PERSON_APPEARANCE_WEIGHT x the appearance distance (vision/appearance.py, 0..1).
PERSON_LOCK_GATE_DEG = 12.0
PERSON_LOCK_GATE_GROW_DPS = 20.0    # +deg of gate per second since the last sighting (28 deg at 0.8 s)
PERSON_LOCK_RANGE_SCALE_CM = 60.0   # range error that costs as much as a full bearing gate
PERSON_LOCK_MAX_RATE_DPS = 60.0     # cap on the predicted sideways motion (room bearing rate)
PERSON_LOCK_MAX_RANGE_RATE_CMPS = 150.0
PERSON_LOCK_RATE_SMOOTHING = 0.5    # EMA weight of the newest rate
PERSON_APPEARANCE_WEIGHT = 2.0
# Re-acquire: for this long after the lost person was last seen, only someone whose appearance distance is at
# most PERSON_APPEARANCE_MATCH_MAX is taken (the best match); after that, the highest score again.
PERSON_LOCK_REACQUIRE_SEC = 10.0
PERSON_APPEARANCE_MATCH_MAX = 0.30
# ...except a LONE person in view, taken unless clearly someone else: the appearance check chooses between people,
# it does not veto the only one (2026-10-28: the operator, re-seen alone, scored 0.41-0.43 and was refused at 0.30).
PERSON_APPEARANCE_LONE_MAX = 0.55
# The locked fingerprint follows lighting and pose: blended PERSON_APPEARANCE_ALPHA toward a sighting that was
# alone in the gate and within PERSON_APPEARANCE_UPDATE_MAX of it (never toward someone else).
PERSON_APPEARANCE_ALPHA = 0.1
PERSON_APPEARANCE_UPDATE_MAX = 0.25
# Lost-person search on clues (behaviors/person_search.py; follow-me and come-here). First pass, 2026-10-28, not
# tuned on hardware. A clue is a room bearing with a weight that fades with PERSON_SEARCH_CLUE_TAU_SEC: where the
# person was last seen (and where they were heading), a person under the bar (PERSON_CLUE_MIN_SCORE up to
# PERSON_MIN_SCORE: the stream's grey "?" boxes), a detection in a frame from mid-turn, a detection the lock
# turned down. Evidence at a bearing is the sum of clues near it (Gaussian, PERSON_SEARCH_CLUE_SIGMA_DEG); a
# direction looked at and found empty keeps PERSON_SEARCH_CHECKED_KEEP of the evidence from clues older than the
# look within +-PERSON_SEARCH_CHECKED_HALF_DEG (about the camera's view). The search turns to the strongest
# direction while it is at least PERSON_SEARCH_MIN_EVIDENCE and looks PERSON_SEARCH_CLUE_DWELL_SEC; with no
# clue left it sweeps FOLLOW_SEARCH_STEP_DEG steps the way the person was moving, up to FOLLOW_SEARCH_MAX_DEG of
# sweeping or PERSON_SEARCH_MAX_SEC in all. A clue seen PERSON_SEARCH_CONFIRM_HITS times within
# +-PERSON_SEARCH_CONFIRM_DEG during one look (and not clearly someone else) counts as the person.
PERSON_CLUE_MIN_SCORE = 0.30
PERSON_SEARCH_CLUE_TAU_SEC = 8.0
PERSON_SEARCH_CLUE_SIGMA_DEG = 12.0
PERSON_SEARCH_CHECKED_HALF_DEG = 22.0
PERSON_SEARCH_CHECKED_KEEP = 0.15
PERSON_SEARCH_MIN_EVIDENCE = 0.25
PERSON_SEARCH_LAST_SEEN_WEIGHT = 1.0
PERSON_SEARCH_HEADING_WEIGHT = 0.6   # where they were walking to, PERSON_SEARCH_LEAD_SEC ahead of last seen
PERSON_SEARCH_LEAD_SEC = 2.0
PERSON_SEARCH_WEAK_WEIGHT = 0.5
PERSON_SEARCH_TURN_WEIGHT = 0.8
PERSON_SEARCH_REJECTED_WEIGHT = 0.6
PERSON_SEARCH_CLUE_DWELL_SEC = 1.2
PERSON_SEARCH_CONFIRM_HITS = 3
PERSON_SEARCH_CONFIRM_DEG = 6.0
PERSON_SEARCH_MAX_SEC = 45.0
IMU_GYRO_LSB_PER_DPS = 131.0

# TIMEBASE_PLAN.md Step 3 (Gap C): a small cross-process history of cumulative IMU heading, so any
# process can ask "what did heading read at time T" for a recent T -- built on top of Steps 1/2's
# now-trustworthy timestamps. NOT pose estimation, NOT fused with anything, NOT wired into any live
# behavior or the map (see the plan's own scope boundary) -- this only maintains the queryable
# history. Recorded from the i2c child's IMU reader on every real sample, regardless of whether
# that sample was interrupt- or poll-driven (IMU_INT_ENABLE), so the two sampling paths do not
# diverge in what gets published.
TIMEBASE_ENABLE = True
TIMEBASE_HISTORY_SEC = 2.0     # ring buffer depth; must exceed worst-case capture-to-query latency
TIMEBASE_MAX_SAMPLES = 512     # ~5s of headroom at the IMU's ~100Hz rate for TIMEBASE_HISTORY_SEC=2.0
IMU_MAX_SAMPLE_AGE_SEC = 0.50
IMU_USE_FOR_DEAD_RECKONING = True
# Legacy rotate-in-place map updates still use a duration-based fallback in behaviors/common.py.
MAP_USE_TIME_BASED_ROTATION_FALLBACK = True

# --- IMU tilt / tip-over detection (drivers/tilt.py) ---
# REPORT ONLY. Nothing may gate motion on tip state; robo is allowed to drive while tipped. The
# point is that the journal says so afterwards. Added 2026-07-30 after a tip-over the software
# had no way to notice.
IMU_ACCEL_LSB_PER_G = 16384.0   # +-2g full scale: qwiic_icm20948.begin() -> setFullScaleRangeAccel(gpm2)
# Chassis axes as (index into (ax,ay,az), sign). The accelerometer reads +1g along the axis that is
# pointing UP, so the axis reading +16384 when upright is "up".
# UP and FORWARD CONFIRMED 2026-07-30 from InfluxDB `imu` history (measured table below).
# LEFT CONFIRMED 2026-08-01: the operator laid the robot on each of the four faces and every one
# reported the correct side, which is exactly the check ay's sign had never had.
IMU_ACCEL_AXIS_FORWARD = (0, 1.0)   # chassis +X = nose   CONFIRMED (nose-up drives ax positive)
IMU_ACCEL_AXIS_LEFT    = (1, 1.0)   # chassis +Y = port   CONFIRMED (all four faces, 2026-08-01)
IMU_ACCEL_AXIS_UP      = (2, 1.0)   # chassis +Z = sky    CONFIRMED (az = +16270 upright)
# The board is not mounted perfectly level: upright measures 3.6deg of tilt, not 0. Measuring
# against this reference instead of raw +Z makes every threshold below mean what it says.
# Measured 2026-07-30 over ~2h of genuinely upright, stationary time.
IMU_TILT_UPRIGHT_REF_RAW = (800.0, -600.0, 16270.0)
IMU_TILT_FILTER_TAU_SEC    = 0.5    # dt-aware EMA (~0.3Hz corner); rejects track/motor vibration
IMU_TILT_GRAVITY_TOL_G     = 0.25   # classify only when filtered |a| is 1g +- this
# Measured poses, 2026-07-30 (InfluxDB `imu`). "raw" is the angle from the +Z axis; "ref" is what
# this code actually computes, i.e. after IMU_TILT_UPRIGHT_REF_RAW removes the mounting offset.
# The thresholds below are in the REF frame -- compare them against the ref column, not raw.
#   upright        ax + 800  ay - 600  az +16270  |a|=0.995g  raw  3.6  ref  0.0 deg
#   "weird tilt"   ax +3050  ay + 320  az +15980  |a|=0.993g  raw 11    ref  8.6 deg  (held ~3h
#                                                                                     before the fall)
#   on its back    ax +9156  ay + 400  az +13435  |a|=0.993g  raw 34    ref 31.7 deg  (the real
#                                                                                     tip-over)
# The actual tip-over is only ~32deg because the chassis came to rest propped, not flat -- so an
# UPRIGHT cone anywhere near 35deg (which looks perfectly reasonable on paper) would have called
# that fall "upright". UPRIGHT_MAX must therefore stay small; test/test_tilt.py pins it.
IMU_TILT_UPRIGHT_MAX_DEG   = 5.0    # <= this is upright (level measures 0.0 against the reference)
# TIPPED_MIN raised 20 -> 46 on 2026-08-01 by operator decision, after tip detection was confirmed
# correct on hardware for all four faces. The tradeoff, stated explicitly: the real 2026-07-30
# tip-over (ref 31.7deg) now commits `tilted` rather than `on_back`. Nothing is lost from the
# journal -- `tilted` is in TIP_ABNORMAL and logs at warning level, and the tilted band is now
# 5-46deg so every propped/partial tip still reports -- but a face is only named past 46deg, i.e.
# only when the chassis is genuinely closer to a side than to level.
IMU_TILT_TIPPED_MIN_DEG    = 46.0   # >= this names a face (on_back/on_front/left_side/right_side)
# Keep hysteresis well below (TIPPED_MIN - UPRIGHT_MAX): the sticky-upright cone is
# UPRIGHT_MAX + HYSTERESIS = 7deg, which must stay under the 8.6deg real pre-fall tilt or that
# early-warning case would never leave `upright`.
IMU_TILT_HYSTERESIS_DEG    = 2.0    # sticky upright: leave above 7deg, re-enter below 5deg
IMU_TILT_INVERTED_MIN_DEG  = 145.0
IMU_TILT_DWELL_SEC         = 0.75   # a candidate must persist this long before committing
IMU_TILT_UNKNOWN_AFTER_SEC = 3.0    # sustained gravity-gate rejection -> unknown

# --- Tilt safety stop (TODO §1, SAF-9; drivers/tilt.py TiltStopGate, navigation/controller.py) ---
# Added 2026-11-05 after `robo halloween` drove nose-up onto a sneaker to 32 deg.
# SCOPE (operator decision 2026-11-05): EVERY driving behavior. The controller brakes any FORWARD
# command (drive_velocity / arc / drive_distance / arc_distance, with or without `safety`, so escape
# and jog included) while the chassis is tilted. Spins and reverse are not gated: reverse is how it
# gets down. Uses robosense's fast tilt (`fast_tilt_deg`: `imu.tilt.fast_tau_sec` = 0.1 s EMA in
# local/robosense.toml, no dwell), never the committed tip state; 2026-11-05 the 0.5 s
# `tilt_deg` let a jog climb to 26 deg before stopping. Without the fast fields (Python backend, old
# daemon) it falls back to `tilt_deg` with a startup warning. Needs the tilt tracker enabled: with
# no tilt at all in the sample the gate fails closed and forward motion stops (tilt_imu_stale).
# Same brake path as the floor/cliff gate (_force_stop_motors(brake=True), stopped_for_safety), and
# it aborts a forward stop ramp like a cliff does.
# Recovery: explore, scan, security, tag search, halloween (patrol and chase) and goto back off
# TILT_STOP_BACKUP_IN and turn away through navigation/runtime.py::hazard_backup_and_turn.
# Other behaviors (follow-me, face follow, jog) only get the stop.
# ON by default: operator decision 2026-11-05, after robot2 jog tests on hardware (stop within
# 0.11-0.28 s of the fast angle passing 12 deg, retry-cap STOP serviced in ~1 ms).
TILT_STOP_ENABLE = True
TILT_STOP_DEG = 12.0               # deg from upright (ref frame) that stops forward motion
TILT_STOP_DWELL_SEC = 0.10         # tilt must stay >= TILT_STOP_DEG this long (5 control ticks)
TILT_STOP_IMU_MAX_AGE_SEC = 0.25   # IMU sample older than this fails closed (225 Hz nominal)
# Latch (2026-11-05, robot2 jog test: forward drive resumed while still on the sneaker when the angle
# rocked under 12 deg for a tick): once tripped, stay tripped until the angle reads below
# TILT_STOP_CLEAR_DEG for TILT_STOP_CLEAR_SEC. While tripped every motor stop BRAKES, never coasts.
TILT_STOP_CLEAR_DEG = 8.0          # deg; robot2 reads ~4 deg at rest against the current upright ref
TILT_STOP_CLEAR_SEC = 0.5
TILT_STOP_SIDE_MIN_ROLL_DEG = 4.0  # |roll| below this: no side, turn by the floor sensors
TILT_STOP_BACKUP_IN = 3.0          # recovery reverse per stop, in (reverse has no sensors, SAF-6)
# Retry cap (SAF-6): this many tilt stops within the window ends the behavior (STOP, back to idle)
# instead of backing up again. Worst-case recovery reverse is therefore
# (TILT_STOP_MAX_STOPS - 1) x TILT_STOP_BACKUP_IN = 6 in per window.
TILT_STOP_MAX_STOPS = 3
TILT_STOP_WINDOW_SEC = 60.0
# Stops within this long of an episode's first stop, with no recovery in between, count and log once:
# a behavior re-sending forward (chase, follow-me, jog keepalives) is braked again every tick of the
# same climb. Braking that goes on still counts once per this period, so it reaches the cap
# (~2-3 s of held forward while tilted ends a behavior that has no recovery).
TILT_STOP_EPISODE_SEC = 1.0
TILT_STOP_PENDING_MAX_SEC = 2.0    # a behavior acts on a tilt stop at most this old
# Extra hold duration used by wiring B (navigation/runtime.py) once bias_needs_recal is true --
# must exceed IMU_STATIONARY_ENTER_DWELL_SEC with margin so the gate actually gets a clean commit
# window, not just barely graze it.
#
# Originally shipped at 1.5s -- live testing on robot1 (2026-09-21, robo scan,
# IMU_STATIONARY_RECAL_MOTION_SEC temporarily shortened to 60s to make staleness reachable in a
# reasonable test window) showed a repeatable double-hold pattern: the first 1.5s hold usually
# didn't quite leave enough margin over the 1.0s dwell (likely eaten by the motor's own brake/stop
# transient), so bias_needs_recal was still true immediately after and a second hold followed
# within ~2s before it actually cleared. 3.0s was live-validated the same session to fix this
# cleanly: single hold per staleness episode, immediately followed by a full clean interval before
# the next one, confirmed twice in a row.
IMU_STATIONARY_RECAL_HOLD_SEC = 3.0
# Wiring B (navigation/runtime.py::hold_for_gyro_recal, called by every driving behavior before a
# move) stops driving for a housekeeping pause once the bias is stale -- a real live-motion behavior
# change, so it has its own gate. Live-validated on robot1 (2026-09-21, then in the roam loop): triggers
# reliably once bias goes stale, holds cleanly, resumes driving afterward with no thrashing. Turned on
# together with IMU_STATIONARY_ENABLE by the same 2026-09-21 operator decision -- see that comment for
# what validation this does and doesn't cover.
IMU_STATIONARY_ACTIVE_RECAL_ENABLE = True

# --- Documentation/BALANCE_PLAN.md Phase 1: pitch / theta_eff telemetry (2026-09-16) -------------------------
# REPORT ONLY, same posture as the tip-over block above -- nothing here gates motion. Ships
# motion_dynamics.PitchEstimator + LongitudinalAccelEstimator's theta_eff/pitch/a_x fields through
# the existing robot_telemetry.py sensor-telemetry loop, so Documentation/BALANCE_PLAN.md's open question #1 (is
# the derived ~10deg brake pitch real, or is track skid actually dominant?) can be answered from
# real data instead of the geometry-only estimate in section 1.1. Default OFF per invariant 5;
# turn on only for a deliberate measurement session, watching logs/queue depth as it comes up.
BALANCE_TELEMETRY_ENABLE = True     # hardware-validated 2026-09-17; left on as a normal telemetry stream
# Deliberately faster than TELEMETRY_IMU_EVERY_SEC=0.1 -- Documentation/BALANCE_PLAN.md section 1.1 puts the
# whole brake-pitch transient at ~100-200ms, so a 10Hz sample would alias right over it. Matches
# MAIN_LOOP_SLEEP_SEC (the navigation control loop's own tick) rather than trying to beat it.
TELEMETRY_BALANCE_EVERY_SEC = 0.02
# Gyro axis carrying rotation about the chassis LEFT axis (pitch rate), as (index into (gx,gy,gz),
# sign) -- same (index, sign) shape as IMU_ACCEL_AXIS_*. Mirrors IMU_ACCEL_AXIS_LEFT's index (1)
# on the assumption the gyro and accel registers share axis order, which is true for this IMU
# part, but the SIGN is a guess, not yet hardware-confirmed the way IMU_ACCEL_AXIS_* was (see that
# block's CONFIRMED notes) -- Documentation/BALANCE_PLAN.md Phase 1 explicitly ships this telemetry specifically
# to confirm or refute a derived-not-measured number, and this axis's sign is exactly the kind of
# thing that confirmation pass should check first (a real nose-down brake should read pitch_deg
# going positive here -- if it goes negative instead, flip this sign, don't touch the math).
IMU_GYRO_AXIS_PITCH = (1, 1.0)
# Complementary filter time constant. Reuses IMU_TILT_FILTER_TAU_SEC's value as a starting point
# (same corner-frequency reasoning: reject track/motor vibration) rather than inventing a new one;
# retune once real brake-transient data exists to compare against.
BALANCE_PITCH_FILTER_TAU_SEC = 0.5
# Time constant for the encoder-derived speed estimate's smoothing pole, before differencing it
# into a_x (see motion_dynamics.LongitudinalAccelEstimator). Confirmed on hardware 2026-09-17 that
# no smoothing at all is unusable: a_x readings of +-1.5-1.9g were logged from a chassis whose top
# speed is ~0.15 m/s -- pure double-difference noise. 0.1s averages over ~5 ticks at the balance
# loop's ~50Hz rate, comfortably shorter than the ~100-200ms brake/launch transient this exists to
# measure (Documentation/BALANCE_PLAN.md section 1.1), so it should suppress quantization noise without
# flattening the real event -- but this number is itself a first-pass guess pending a second
# hardware pass; retune from there.
BALANCE_ACCEL_FILTER_TAU_SEC = 0.1

# Closed-loop primitive spin tuning
SPIN_CLOSED_LOOP_ENABLE = True
SPIN_CLOSED_LOOP_MAX_ITERS = 3
SPIN_CLOSED_LOOP_DEADBAND_DEG = 2.0
SPIN_CLOSED_LOOP_CORRECTION_GAIN = 0.85
SPIN_CLOSED_LOOP_MIN_CORRECTION_DEG = 3.0

# Encoder-based spin primitive
# Approx wheel travel required per commanded degree of in-place rotation.
# Tune on hardware if the robot under/overshoots consistently.
# recalibrated 2026-07-22 (ramp ON, post encoder-scale-fix): 0.0614 and 0.0623 both under ~5deg,
# 0.0642 lands good. Needed more than tick-math predicted (slip absorbs part of each K bump).
# This scalar is the direction-agnostic base still used by the calibration/analysis tools
# (spin_calibrate, spin_map_check, spin_coast_test). The live spin primitive uses the per-direction
# values below.
SPIN_ENCODER_INCHES_PER_DEG = 0.0642
# Per-direction spin calibration (2026-07-24). After a track hardware fix that removed the old
# CW/CCW inconsistency, a residual DIRECTIONAL over-spin remained: a commanded 360deg landed at
# ~380deg CW (+20) and ~385deg CCW (+25). deg sign convention: positive deg = CW, negative = CCW
# (see robo help + _handle_spin). Modeled as a SCALE (not a fixed additive coast) so the correction
# is proportional at every angle: K_dir = 0.0642 * 360/actual. An additive coast comp of 20-25deg
# would zero out the small correction spins the behaviors rely on (robotSpin(+-10/15), relocalize
# +-25deg) via the max(0, |deg|-comp) clamp, so scale is the right fit. Re-measure with
# spin_calibrate.py --dir cw/ccw if the surface or tracks change again.
# CW re-measured 2026-07-24 on the CLEAN encoder (own-thread jitter fix) + charged battery via a
# 1080deg triple-spin: undershot 40deg total (~13.3deg/turn), i.e. 1040 actual for 1080 commanded.
# 0.0592 * 1080/1040 = 0.0615. (Prior 0.0592 was tuned on the jittery encoder/draining pack.)
SPIN_ENCODER_INCHES_PER_DEG_CW = 0.0615   # 0.0592 * 1080/1040
# CCW re-measured 2026-07-24 on the clean encoder + charged battery via a 1080deg triple-spin:
# undershot 45deg total (~15deg/turn), i.e. 1035 actual for 1080 commanded. 0.0592 * 1080/1035 =
# 0.0618. Lands ~equal to CW (0.0615) — both directions were systematically low on the old 0.0592.
SPIN_ENCODER_INCHES_PER_DEG_CCW = 0.0618  # 0.0592 * 1080/1035
SPIN_ENCODER_TIMEOUT_BUFFER_SEC = 1.5
SPIN_ENCODER_TIMEOUT_MIN_SEC = 0.75
SPIN_ENCODER_TIMEOUT_MAX_SEC = 12.0
SPIN_ENCODER_EST_FULL_SPEED_IPS = 6.0
# DEFAULT spin PWM, not a fixed one. This said "all in-place spins run at fixed 100% PWM" from
# 2026-06-13 until 2026-08-01, but that stopped being true on 2026-07-22 when
# navigation/controller.py::_handle_spin changed to honour the CALLER's speed and fall back to
# SPIN_PWM only when none is given (it previously hardcoded this and ignored callers entirely).
# Behaviour-issued spins therefore run at whatever they pass -- see SCAN_CLEAR_SPIN_SPEED, whose
# 0.8 was stalling the chassis while this comment insisted every spin was at 100%. The stale
# comment cost real diagnosis time on 2026-08-01; encoder count still controls the angle.
SPIN_PWM = 1.0
# Fixed coast compensation: every in-place spin overshoots its target by a roughly constant
# ~1deg (brake coast + encoder-cut granularity), which is negligible on a 360 but ~2.8% on a 45.
# Stop each spin this many degrees early so the residual carries it onto target across ALL angles.
# A fixed subtraction (not a K change) is the right fit for a fixed additive error. Measured at
# K=0.0631 with ramp ON: 360 +1.0deg, 90 +0.75deg, 45 +1.25deg per spin. - 2026-07-22
# Raised 1.0 -> 6.0 on 2026-07-24: after the per-direction scale retune both CW and CCW still
# occasionally overshot ~5deg (variable coast), so trim 5 more degrees off both directions
# uniformly. Applies to both directions equally (unlike the per-direction K above). Commanded
# spins <=6deg now target 0 and no-op, but no behavior commands that small (smallest is +-10deg).
SPIN_COAST_COMP_DEG = 1.0
# A spin stops when gyro_deg + (current turn rate x this) reaches the target: the tracks still turn for the gyro
# poll lag + brake time after the cut, and that distance scales with speed (a fixed comp can't fit 3 and 90).
SPIN_STOP_LEAD_SEC = 0.08

# Scan-mode obstacle handling
SCAN_STOP_DISTANCE_IN = 4.72
# RAISED 2026-08-01 (operator decision) after an attended scan showed the clearing spin was not
# turning the chassis. Baseline at 0.8/0.6 over 8 minutes of scan: 35 spin-binds, 32 spin STALLS,
# 15 escapes, 15 "successes", 0 give-ups. Binds and stalls ran ~1:1.
#
# The stalls are the tell. spin_bind_check exists because an encoder-terminated spin whose tracks
# SLIP still reports success -- i.e. a genuine wedge shows the encoder reaching FULL target. These
# spins did the opposite: `navigation spin stall measured_inches=0.943 target_inches=3.111`, with
# enc_deg of only 11-24 on a commanded 56-69 deg. The spin was not completing at all, which is not
# the failure mode the bind check was built to catch. Meanwhile `robo spin 90` at speed 1.0 in the
# same box achieved 84.7/90 deg (94%), and binds kept firing with the floor sensors reading 22-25 cm
# clear. Conclusion: at 0.8 the clearing spin lacked the torque to rotate the chassis, and
# spin_bind_check cannot tell "wedged" from "not enough PWM" -- both look like "wheels moved a bit,
# chassis did not". Every escape downstream of that was chasing a phantom wedge.
#
# Note the ramp compounded it: VELOCITY_RAMP_SPIN_MIN_SPEED=0.6 ("an in-place spin STALLS below
# ~0.6") ramps over 0.5 s, and a 60 deg spin lasts only ~1.3 s, so much of it ran within 0.2 of the
# stall floor. At 1.0 the ramp still starts at 0.6 but reaches full PWM with margin.
SCAN_CLEAR_SPIN_SPEED = 1.0    # was 0.8 -- see above; 0.8 stalled instead of turning
# 0.6 -> 0.8 -> 1.0 on 2026-08-01. The 0.6->0.8 step was measured and barely moved the needle:
# encoder telemetry gave median 2.73 in/s at 0.6 vs 2.93 in/s at 0.8 (~7%, where 33% was expected).
# Reason: in a confined space robo hits a hazard every few seconds, so forward bursts are short and
# spent mostly inside the launch ramp, whose START speed is VELOCITY_RAMP_DRIVE_MIN_SPEED (0.4)
# regardless of the commanded ceiling -- raising the ceiling does nothing if you never reach it.
# VELOCITY_RAMP_DRIVE_UP_SEC was halved at the same time; see its note.
# Settled at 0.8 on 2026-08-01 after the ramp fix, by operator judgement watching it drive.
# NOTE this 0.8 is NOT the old 0.8. Until the ramp fix (navigation/controller.py, same day) an
# autonomous re-issue restarted the accel ramp every ~100 ms, so ANY commanded speed was delivered
# as roughly 0.4-0.5 PWM. 1.0 was tried first and looked right; 0.8 is the deliberate step back from
# full tilt now that the commanded value actually reaches the motors.
SCAN_FORWARD_SPEED = 0.8

# Forward overhead-obstacle guard (top-mounted 8x8 ToF). The two proximity sensors are
# low and pitched 45deg down, so they miss overhangs at the robot's own height (a chair
# seat, a table edge) and the robot rams its top into them. The VL53L5CX sits at 33cm
# (VL53L5CX_HEIGHT_CM) and faces forward during scan-drive, so it can see
# them. A hazard = >= MIN_ZONES zones returning inside the collision volume: ahead within
# STOP_DISTANCE_CM, within +-HALF_WIDTH_CM laterally, at a height MIN..MAX that would
# strike the robot body. STOP_DISTANCE is larger than the proximity stop
# to cover the 5Hz ToF frame latency + braking. STOP_ENABLE gates whether a detection
# actually stops+turns the robot; keep False first to watch the telemetry against a real
# obstacle, then arm it. ENABLE turns the whole detector (and its telemetry) on/off. (2026-07-22)
SCAN_OVERHEAD_ENABLE = True
SCAN_OVERHEAD_STOP_ENABLE = True  # ARMED 2026-07-23 after chair validation (probe + camera-overlay)
# NOTE: this threshold is on x = forward distance from the robot's CENTER of rotation, which
# includes the sensor forward offset (VL53L5CX_FORWARD_OFFSET_CM, 11.43cm since the 2026-09-24
# re-measure; 10.8 before). So a 30cm-DEPTH return sits at x~=41cm. Tune from the telemetry
# against a real chair (STOP_ENABLE=False) before arming.
#
# ⚠️ THE UNITS ARE NOT WHAT THE OVERLAY SHOWS. This threshold is on x = forward distance from the
# CENTRE OF ROTATION, while the camera overlay and the `tof(min=)` telemetry show the sensor's RAW
# reading (forward depth). The sensor sits VL53L5CX_FORWARD_OFFSET_CM (11.43 cm) ahead of centre, so at
# the home tilt raw 10 cm -> x ~= 21 and raw ~17 cm -> x = 28.
#
# Standoff. The bumper is at ROBOT_LENGTH_CM/2 = 14.6 cm ahead of centre (the tread fronts at 14.0 cm),
# only ~3 cm in front of the sensor face, so 28 leaves ~13 cm of clearance ahead of the bumper. Robo moves
# ~15-19 cm/s and the 8x8 runs at 5 Hz, ~3-4 cm per frame: 28 is three to four frames of warning. 21 (~6 cm
# of clearance) fired at contact with a cabinet at ~19 cm/s; at 14.6 the trigger point is the bumper itself.
SCAN_OVERHEAD_STOP_DISTANCE_CM = 28.0
SCAN_OVERHEAD_MIN_HEIGHT_CM = 8.0
SCAN_OVERHEAD_MAX_HEIGHT_CM = 42.0
SCAN_OVERHEAD_HALF_WIDTH_CM = 12.0   # ROBOT_WIDTH_CM/2 (9.5) + margin
# 2026-07-23: 3 (was 2) so a chair just clipping the width edge (1-3 flickering zones) doesn't
# trip it; a real overhang ahead gives 36-44 zones
SCAN_OVERHEAD_MIN_ZONES = 3
# Camera obstacles (vision/floor_obstacles.py + navigation/camera_obstacles.py, Documentation/LOCALIZATION_PLAN.md §4;
# REQUIREMENTS PER-3): bases of things that are not floor, for what the 8x8 cannot see (matte black, thin, specular).
# ENABLE runs the detector and the memory and logs what they would stop for; STOP_ENABLE also stops a forward drive
# through the overhead-hazard path. It only ever adds a hazard. Both off until the obstacle recordings pass.
CAMERA_OBSTACLE_ENABLE = False
CAMERA_OBSTACLE_STOP_ENABLE = False
# `robo obstacle-stop off` lifts the drive gate's obstacle stops (floor pair obstacle, 8x8 overhead, camera
# memory) for testing, for at most this long or until `robo obstacle-stop on` or a restart. Cliffs, floor-sensor
# faults, stale data and tilt still stop the robot.
OBSTACLE_STOP_OVERRIDE_SEC = 600.0
CAMERA_OBSTACLE_BLOCK_PX = 0             # block side in capture pixels; 0 = 8 per 640 px of width
CAMERA_OBSTACLE_TOP_FRAC = 0.5           # blocks cover the frame from this fraction of its height down
CAMERA_OBSTACLE_REF_BLOCK_ROWS = 2       # bottom block rows the floor model learns from
CAMERA_OBSTACLE_LEARN_RATE = 0.03        # floor model update per frame
CAMERA_OBSTACLE_WARMUP_FRAMES = 30       # frames of learning before any base is reported
CAMERA_OBSTACLE_FLOOR_P_MIN = 0.004      # model probability (bin + neighbours) below this = not floor
# The model learns and reports only while both of the 8x8's bottom zone rows see floor (facing a wall up close there is
# none in view): this many valid zones per row within this height of the floor.
CAMERA_OBSTACLE_FLOOR_MIN_ZONES = 3
CAMERA_OBSTACLE_FLOOR_Z_CM = 5.0
CAMERA_OBSTACLE_RUN_BLOCKS = 3           # non-floor blocks stacked upward to count as an obstacle
CAMERA_OBSTACLE_MAX_RANGE_CM = 250.0     # bases ranged farther than this are ignored
CAMERA_OBSTACLE_MERGE_CM = 12.0          # a base this close to a remembered point refreshes it
CAMERA_OBSTACLE_MIN_HITS = 2             # frames that must see a point before it can stop the robot
CAMERA_OBSTACLE_CLEAR_MISSES = 3         # in view with no base near it this many frames: forgotten
CAMERA_OBSTACLE_MEMORY_SEC = 30.0        # out of view (e.g. too close to see) it is kept this long
CAMERA_OBSTACLE_STOP_DISTANCE_CM = 30.0  # forward distance from the robot centre that stops a drive
CAMERA_OBSTACLE_HALF_WIDTH_CM = 12.0     # corridor half-width, as SCAN_OVERHEAD_HALF_WIDTH_CM

# --- Documentation/BALANCE_PLAN.md Phase 2: approach governor (2026-09-17) -----------------------------------
# Tapers a speed CAP against mapping.sweep.forward_clearance_cm()'s reading -- the primary fix for
# "robo hits walls when it stops suddenly" (section 1.1): shedding speed BEFORE the SCAN_OVERHEAD_
# STOP_DISTANCE_CM=21 / SCAN_STOP_DISTANCE_IN=4.72(~12cm) hard gates fire reduces both the skid and
# the brake-induced pitch that eats the remaining standoff. Reuses SCAN_OVERHEAD_HALF_WIDTH_CM/
# MIN_HEIGHT_CM/MAX_HEIGHT_CM at the call site (navigation/controller.py) rather than new corridor
# constants here -- sharing them with the overhead-hazard detector is what keeps the two from
# drifting apart (see forward_clearance_cm's own docstring).
# Default OFF per invariant 5. Per the operator decision recorded in the plan: once turned on, the
# governor is ALWAYS ON regardless of pan/tilt and applies to manual AND autonomous drive alike --
# there is no separate arming flag for either of those, only this one.
APPROACH_GOVERNOR_ENABLE = True      # hardware-validated 2026-09-17 (found+fixed a real bug: the
# sensor hub proxy never exposed distance_array_enable, so the governor silently never engaged on
# real hardware until that was fixed -- see drivers/sensor_hub_proxy.py)
# Starting points from Documentation/BALANCE_PLAN.md Phase 2, explicitly NOT yet tuned against the real 8x8
# frame rate under motion load (open question #2 -- idle-only measured so far, see Documentation/BALANCE_PLAN.md
# section 3). far ~= 100cm: begin tapering well outside the 28cm/12cm hard gates. near ~= 25cm:
# reach creep speed with real margin still ahead of them.
APPROACH_TAPER_FAR_CM = 100.0
APPROACH_TAPER_NEAR_CM = 25.0
# Never below MOTION_MIN_SPEED (0.6) -- that floor exists because commanding less than it doesn't
# reliably move the chassis at all (see motion_ramp.py's carpet findings); a governor cap that
# crawls slower than the chassis can reliably turn would just replace "hit the wall" with "grind to
# a halt short of where it should stop," which is not a win.
APPROACH_CREEP_SPEED = 0.6
# Cap can RISE (clearance improving) no faster than this fraction of full speed per second -- the
# 5Hz-vs-50Hz rule in Documentation/BALANCE_PLAN.md section 3 ("the governor cannot chase a 5Hz signal at 50Hz").
# 1.0 recovers a full cap-to-1.0 climb in about a second; a fresh reading that LOWERS the cap is
# never rate-limited (see motion_dynamics.ApproachGovernor).
APPROACH_RELEASE_PER_SEC = 1.0
# Cap DECAYS toward APPROACH_CREEP_SPEED at this rate once the 8x8 frame is genuinely stale (older
# than APPROACH_MAX_AGE_SEC) -- faster than the release rate above because a fault-like loss of
# forward-clearance data is a real degradation, not routine 5Hz cadence.
APPROACH_DECAY_PER_SEC = 2.0
# Staleness bound. Section 3's own idle measurement put the 8x8's frame interval p95 at 300ms; this
# sits comfortably above that (not the 200ms nominal, per the plan's explicit instruction) so
# normal inter-frame gaps are never misread as staleness, while a genuine multi-frame outage still
# gets caught promptly. Still unmeasured under motion load -- retune once that data exists.
APPROACH_MAX_AGE_SEC = 0.5

PROXIMITY_POLL_HZ = 20.0
# --- wake-word listening ---
# OFF BY DEFAULT since 2026-08-02, on measurement, not preference. openwakeword runs continuous
# TFLite inference in a C extension that does not release the GIL, and it was the single largest
# source of sensor-sampling jitter in this process. Measured A/B at rest, 3 min each:
#
#                        audio ON   audio OFF
#   IMU Hz                   93.1       98.4     <- never reached 98 before
#   IMU gaps >=20 ms         1324          3
#   IMU worst gap         41.3 ms    25.6 ms
#   encoder Hz               47.7       49.6
#   encoder worst gap     39.5 ms    23.6 ms
#   proximity worst gap   69.3 ms    53.6 ms
#   canary (no I2C) worst 30.2 ms    15.9 ms
#
# The tradeoff is explicit: VOICE control is gone. The FIFO/web command path is untouched, so
# `./robo <cmd>` and the web UI still work, and the operator deprioritised voice in favour of sensor
# quality for SLAM. Two known bonuses: the mic false-triggering a phantom `stop` on the robot's own
# motor noise (one unexplained occurrence; see the note below) can no longer happen.
#
# ^^^ EVERYTHING ABOVE THIS LINE IS HISTORY AS OF 2026-08-03. The proper fix it describes -- running
# openwakeword in its own PROCESS -- was done (stage 1 of the process migration), so the tradeoff it
# documents no longer exists.
#
# Measured with voice ON both ways, identical code on disk, under motion:
#
#                        thread   process
#   IMU worst gap        99.5ms    29.3ms
#   IMU rate             82.6Hz    96.8Hz
#   encoder worst       100.1ms    29.9ms
#   proximity worst     162.5ms    55.0ms
#
# Voice-ON-in-a-process now measures about the same as voice-OFF used to, so this is back ON at the
# operator's request (2026-08-03).
#
# On the "phantom stop" story attached to this setting: ONE endurance run ended 43 s in on a voice
# `stop`. That happened. The attribution to the robot's own motor noise did NOT come from a
# measurement -- it was inferred from that single event, and the operator has run this for years
# without a recurrence. Do not repeat it as established fact.
#
# If it ever recurs, `stop` uses a 0.20 model threshold against 0.50 for every other command and 0.75
# for the wake word (audio_pipeline.py), so ambient speech is at least as plausible as motor noise.
# Log the model score alongside the command before theorising.
#
# There is deliberately NO env-var escape hatch here -- ROBO_DISABLE_AUDIO was removed 2026-08-03.
# To run without voice, set this constant False: visible in the diff and in the startup log line.
AUDIO_WAKEWORD_ENABLE = True

# --- audio interface selection (voice agent, added 2026-09-11) -----------------------------
# Which listener implementation runs when AUDIO_WAKEWORD_ENABLE is True. OPENWAKEWORD is every
# robot's default and is BYTE-IDENTICAL to pre-existing behavior: each recognized phrase maps
# straight to a hardcoded command id, no general language understanding. OPENAI_REALTIME is the
# alternate interface (voice/openai-realtime-agent branch): the SAME local wake-word trigger
# ("rowbow") opens a bounded OpenAI Realtime API session that understands arbitrary phrasing and
# calls generic list_commands/run_command tools (see command_catalog.py, audio_openai_realtime.py)
# instead of scoring the other 7 per-phrase direct-command models. Overridable per-machine via
# config_local.py (see robot-configs/config_local.py.example), or for one run via env var AUDIO_INTERFACE.
AUDIO_INTERFACE_OPENWAKEWORD = "OPENWAKEWORD"
AUDIO_INTERFACE_OPENAI_REALTIME = "OPENAI_REALTIME"
AUDIO_INTERFACE = os.environ.get("AUDIO_INTERFACE", "").strip().upper() or AUDIO_INTERFACE_OPENWAKEWORD

# --- audio OUTPUT routing (USB speaker, 2026-09-13) ----------------------------------------
# robot1 gained a USB speaker (Jieli UACDemoV1.0, ALSA card 4) on 2026-09-13; output had been the
# Pi's own bcm2835 headphone jack. Routing lives in ONE place -- the PipeWire/PulseAudio default
# sink (`wpctl set-default <id>`, persisted by node name in ~/.local/state/wireplumber/
# default-nodes) -- and both of the robot's two output paths follow it:
#   * robot_speech.speak() -> espeak -> ALSA "default" -> pulse -> default sink (always has).
#   * audio_openai_realtime._open_speaker_stream() -> alsaaudio, which opens
#     audio_pipeline.ALSA_DEFAULT_DEVICE ("default", also pulse) unless this is set.
# That is why this is empty by default. It used to hardcode a match on "Headphones", which on a
# robot that HAS a headphone jack silently wins over the default sink no matter what the sink is
# set to -- the bug this replaces.
#
# Set to a LITERAL ALSA device name ("hw:4,0", "plughw:4,0") ONLY to pin Realtime playback to one
# device against the system default; note that pins just that one path, and espeak would still
# follow the default sink. Before the 2026-09-23 PyAudio -> alsaaudio migration this matched a
# substring against PortAudio's device list ("UACDemoV1.0", "Headphones", ...) -- alsaaudio opens
# a device by its exact ALSA name instead (see AlsaPcmStream in audio_pipeline.py), so a
# human-readable substring no longer resolves to anything.
AUDIO_OUTPUT_DEVICE_NAME = ""

# espeak's -a amplitude for every robot_speech.speak() call. espeak's own scale is 0-200; this was
# a hardcoded 120 in speak()'s signature until 2026-09-13.
#
# ⚠️ Do not "fix" this by raising it again. On 2026-09-13 it went 120 -> 200 while chasing a
# too-quiet USB speaker, and that turned out to be the wrong stage: the real problem was the sink
# and the card's own PCM mixer both sitting at 40% (-17.37 dB). With those at max, 200 was then too
# loud by ear and the operator set this to 100 -- espeak's own stock default, and now BELOW where
# it sat for years. Loudness belongs in the sink/hardware mixer (`wpctl set-volume`,
# `amixer -c <card> sset PCM 100%`); this stage is purely digital and buys volume only by eating
# headroom, so raising it past ~150 trades clarity for level.
SPEECH_AMPLITUDE = 100

# --- local TTS engine selection (robot_speech.speak(), added 2026-09-16) -------------------
# ESPEAK is every robot's default: near-zero latency (a formant synth, no model to load), but the
# voice is dated. PIPER is a neural alternative (github.com/rhasspy/piper, `pip install piper-tts`)
# that sounds far more natural, at a real cost measured on robot1's Pi 4 CPU: ~10-15s to load the
# ONNX voice into onnxruntime the FIRST time speak() is called after boot (robot_speech.py loads it
# once and keeps it warm -- the standalone `piper` CLI would pay this on every single call, which
# is a non-starter), then ~1.5-2.5s of synthesis per short status phrase ("Battery low", "Wake up")
# once warm -- still slower than realtime, unlike espeak's near-instant playback. Overridable per-
# machine via config_local.py (see robot-configs/config_local.py.example), or for one run via env var TTS_ENGINE.
TTS_ENGINE_ESPEAK = "ESPEAK"
TTS_ENGINE_PIPER = "PIPER"
TTS_ENGINE = os.environ.get("TTS_ENGINE", "").strip().upper() or TTS_ENGINE_ESPEAK

# The lightest English voice in Piper's own catalog (huggingface.co/rhasspy/piper-voices): every
# "low" quality tier voice is the same ~63MB regardless of speaker (quality tier fixes the model
# architecture size, not the specific voice) and there is no smaller "x_low" tier for English as of
# 2026-09-16. ryan-low was picked as a male voice at that same lightest tier. Model files are NOT
# committed to this repo (63MB, third-party, trivially re-downloadable) -- see Documentation/SETUP.md for the
# download step; models/piper/ is gitignored.
PIPER_MODEL_PATH = "models/piper/en_US-ryan-low.onnx"
PIPER_MODEL_CONFIG_PATH = PIPER_MODEL_PATH + ".json"
# Piper's playback level as a fraction of 1.0, passed to paplay --volume (Piper itself has no
# amplitude knob). 2026-10-14: operator trimmed it 5% to sit closer to the OpenAI Realtime voice,
# which stays softer even after OPENAI_REALTIME_OUTPUT_GAIN's limiter-backed +3 dB.
PIPER_PLAYBACK_VOLUME = 0.95

# The OpenAI Realtime path's equivalent of SPEECH_AMPLITUDE, and the only one it has: the Realtime
# API exposes NO volume/level parameter in its session config (voice and persona affect delivery,
# not amplitude), so the model's PCM arrives at a fixed level and any gain must be applied locally.
# Applied in audio_openai_realtime.py's speak_chunk with int16 saturation, not wraparound.
# 1.0 = untouched, which is the default deliberately: unlike espeak's -a, nothing here is known to
# have headroom to spend. Each session logs "realtime playback level: peak=... (-N.N dBFS)" -- read
# that line from a real session first, then raise this by at most the headroom it reports (-6 dBFS
# means roughly 2.0 is the ceiling). A run reporting clipped_samples > 0 is set too high.
# 2026-10-14 (operator: Realtime sounds softer than espeak): six sessions peaked at -0.2..-2.3 dBFS,
# so there is no headroom for plain gain -- the voice is quieter on AVERAGE (natural speech is
# peaky; espeak is dense), not at its peaks. Raised +3 dB with a soft limiter above
# OPENAI_REALTIME_LIMIT_KNEE (fraction of full scale) that rounds peaks off instead of hard-
# clipping them. The session log's limited_samples counts how often the knee was crossed.
OPENAI_REALTIME_OUTPUT_GAIN = 1.4
OPENAI_REALTIME_LIMIT_KNEE = 0.75

# Bounds session cost/connection time -- a wake-word-triggered OpenAI session that runs away (model
# keeps talking, or a stuck tool call) still ends here rather than staying open indefinitely.
OPENAI_REALTIME_MAX_SESSION_SEC = 120.0
# Closed early once the exchange looks over: no audio activity and no in-flight tool call for this
# long inside an open session.
OPENAI_REALTIME_SILENCE_TIMEOUT_SEC = 12.0
OPENAI_REALTIME_MODEL = "gpt-realtime-2.1"
OPENAI_REALTIME_VOICE = "cedar"
# Log what the voice session heard (OpenAI transcribes the mic audio it was sent) and what it said, beside each
# tool call it made, so a command it sent can be traced to the words behind it. The text stays in the robot's journal.
OPENAI_REALTIME_LOG_TRANSCRIPTS = True
OPENAI_REALTIME_TRANSCRIPTION_MODEL = "gpt-4o-mini-transcribe"
# (The "rowbow" trigger threshold this interface used to keep here, OPENAI_REALTIME_WAKE_THRESHOLD,
# is now the shared WAKE_* block below -- both interfaces run the same wake_detector.py.)

# --- "rowbow" wake-word decision (wake_detector.py, added 2026-11-06) -----------------------
# Shared by BOTH interfaces: the OpenWakeWord command listener (audio_pipeline.py) and the OpenAI
# Realtime trigger (audio_openai_realtime.py) score the same rowbow.tflite and hand each score to
# the same WakeWordDetector. Until 2026-11-06 both fired on any single ~100 ms chunk at >= 0.75
# (hardcoded in audio_pipeline.py, a copy here), which the operator found both too eager (false
# wakes) and too strict (misses). Fires on either:
#   * STRONG: WAKE_PATIENCE_FRAMES consecutive chunks >= WAKE_THRESHOLD, or
#   * REPEAT: two DISTINCT peaks, each WAKE_PATIENCE_FRAMES consecutive chunks >= WAKE_LOW_THRESHOLD,
#     within WAKE_REPEAT_WINDOW_SEC -- the operator saying it again after a miss. "Distinct" means
#     the score fell back below WAKE_LOW_THRESHOLD for WAKE_PEAK_GAP_SEC in between; one utterance
#     stays above threshold for several chunks and must not count twice.
# Patience exists because noise false-triggers tend to be one-chunk spikes, while a spoken word
# holds its score for a few chunks.
#
# Operator tuning: strong 0.81, repeated-hit 0.65. Earlier robot1 recordings peaked at 0.750-0.854
# (median 0.822), so a typical single "rowbow" clears the strong threshold. Tune from real-use
# wake peak logs.
WAKE_THRESHOLD = 0.81
WAKE_LOW_THRESHOLD = 0.65
WAKE_PATIENCE_FRAMES = 2
WAKE_REPEAT_WINDOW_SEC = 5.0
WAKE_PEAK_GAP_SEC = 0.5
# Every rowbow peak whose max reaches this is logged once (INFO, "wake peak: ...") with its max,
# chunks above each threshold, VAD state and outcome -- the data for tuning the numbers above.
# Grep the journal for "wake peak" after a session of real use.
WAKE_LOG_FLOOR = 0.30
# Silero voice-activity gate (openwakeword's bundled VAD, onnxruntime): a rowbow score counts only
# if the VAD saw speech within the last WAKE_VAD_LOOKBACK_SEC. Lookback, not "this chunk", because
# the wake score peaks at the END of the word, after most of its speech. Rejects non-speech false
# wakes (motor noise, clatter, music) but not other speech such as a TV. Applied to rowbow ONLY --
# deliberately not to `stop` or the command models, so it can never cost a STOP. 0 disables.
# 0.3, not Silero's usual 0.5: on 2026-11-06 a lone espeak "rowbow" through robot1's speaker scored
# only 0.36-0.42 (Piper 0.55-0.86), and 0.5 blocked most of those; mic silence scores ~0.03.
WAKE_VAD_THRESHOLD = 0.3
WAKE_VAD_LOOKBACK_SEC = 1.0

# Voice/style instructions layered on top of the functional system instructions (tool-use rules
# etc. in audio_openai_realtime.py) -- purely a personality knob, easy to tweak without touching
# code. Operator-supplied 2026-09-11 (cowboy drawl); replaced 2026-10-14 at operator request with
# brief, to-the-point, fun and cool.
OPENAI_REALTIME_PERSONA = """Voice: Relaxed, upbeat, and cool. Confident and easygoing, never stiff or formal.

Brevity: Keep every reply as short as possible -- one short sentence whenever you can. No preamble,
no recaps, no filler, no narrating what you are about to do, no extra superfluous language.

Phrasing: Casual and fun, like a friend who is happy to help. For example:
"Yeah, sure, I can do that, no problem." "On it." "Done."

Tone: Chill and positive, with a bit of personality, but never wordy."""

# OpenAI-mode status speech (robot_speech.speak): every speak() line uses the speech endpoint in
# OPENAI_REALTIME_VOICE instead of Piper/espeak, so the robot keeps one voice after the live session
# closes. Falls back to TTS_ENGINE on any failure; OPENAI_TTS_TIMEOUT_SEC bounds how long a line
# can block when the network is down. 2026-10-14 operator request.
OPENAI_TTS_MODEL = "gpt-4o-mini-tts"
OPENAI_TTS_INSTRUCTIONS = "Relaxed, upbeat, and cool. Confident and easygoing, brief and clear."
OPENAI_TTS_TIMEOUT_SEC = 6.0
PY_SWITCH_INTERVAL_SEC = 0.0
GC_PAUSE_LOG_ENABLE = True

# --- process isolation (2026-08-02) ---------------------------------------------------------
# The migration off the single-GIL threaded architecture. See AGENTS.md "TOP PRIORITY" for the
# evidence; the one-line version is that an identical sleep(10 ms) loop measured 99.1 Hz / 10.4 ms
# worst in its own process and 94.0 Hz / 30.2 ms worst as a thread in robotmain, same machine, same
# moment. The jitter is inside the interpreter, so no OS knob above can reach it -- only a process
# boundary can.
#
# Each stage is a separate flag so any one of them can be reverted at runtime without a code change.
# That matters more than usual here: these move hardware-adjacent subsystems, and "set the flag back
# and restart" needs to be a 10-second operation when something misbehaves on the robot.
# Each flag is also overridable by an env var of the same name, so a stage can be turned off (or on)
# for ONE run without editing this file -- `PROC_MAPPING_PROCESS=0 systemctl --user restart ...`.
# That is what makes an A/B measurable: the two runs then differ in exactly one variable, with
# identical code on disk. It is also the fastest revert available if a stage misbehaves on hardware.
def _proc_flag(name: str, default: bool) -> bool:
    raw = os.environ.get(name, "").strip().lower()
    if raw in ("1", "true", "yes"):
        return True
    if raw in ("0", "false", "no"):
        return False
    return default


PROC_WAKEWORD_PROCESS = _proc_flag("PROC_WAKEWORD_PROCESS", True)   # stage 1: openwakeword/TFLite
PROC_MAPPING_PROCESS = _proc_flag("PROC_MAPPING_PROCESS", True)     # stage 2: raycasting while driving
ROBOSENSE_SHM_PREFIX = os.environ.get("ROBOSENSE_SHM_PREFIX") or "robosense"
#
# STAGE 4 (2026-08-07, defaults ON as of 2026-08-09 -- operator request) -- revisits "no stage 4"
# under a different design. The original objection was to full frames crossing the boundary on a
# synchronous detect->drive loop -- see AGENTS.md. This stage instead publishes only small detection
# METADATA through the same latest-value seqlock pattern stage 3 already uses for sensors
# (procs/shm_slot.py), so no raw frame ever crosses. All four camera-dependent behaviors
# (apriltag/relocalize/security/tracking) are cut over and hardware-validated, including one live
# `robo find-april-tag` run under operator supervision. See vision/vision_proc.py,
# vision/vision_proxy.py, and the vision-process-split plan for the full design.
#
# KNOWN OPEN ISSUE, unlike stage 3's "IS ON" note above: apriltag search/follow shows overshoot and
# oscillation under this stage, under active investigation as of 2026-08-09 -- suspected cause is the
# main loop (up to 50 Hz) re-evaluating steering against the SAME stale tag reading several times per
# vision-process publish cycle, unlike the old synchronous path where one capture+detect was coupled
# to one steering decision. Not yet root-caused or fixed. If this regresses further or another
# behavior shows the same symptom, the revert is one flag and a restart:
#   PROC_VISION_PROCESS=0 systemctl --user restart robot.service
PROC_VISION_PROCESS = _proc_flag("PROC_VISION_PROCESS", True)  # stage 4: camera + CV
VISION_PUBLISH_HZ = float(os.environ.get("VISION_PUBLISH_HZ") or 10.0)
# While idle, keep watching: person detection plus face finding and recognition, drawn on the web stream
# (vision MODE_WATCH). Only when the Coral runs both detectors -- on CPU/HOG/dlib that would be ~1 s of
# CPU per frame, all day, so idle stays detector-free there. Costs the idle stream's frame rate (~5.6 fps
# instead of 10 on robot2; README §1.0).
VISION_IDLE_WATCH = os.environ.get("VISION_IDLE_WATCH", "1").strip() not in ("0", "false", "False")

# Person map (mapping/person_map.py): mark where people and dogs are on the map while any behavior runs,
# and clear a mark once the camera looks at that spot and nobody is there. Session-only (maps/people.json,
# never part of a saved map); display/data only, the planner ignores it.
PERSON_MAP_ENABLE = os.environ.get("PERSON_MAP_ENABLE", "1").strip() not in ("0", "false", "False")
PERSON_MAP_LABELS = ("person", "dog")
# Household objects: the COCO classes found indoors in a home, sorted by what the map does with them. The person
# detector pass reports them as "objects" (vision/vision_proc.py), drawn cyan on the stream. Range comes from the
# box's bottom edge on the floor (mapping/person_map.py), so only classes that stand on the floor are mapped.
# Anchors: fixed or rarely moved. Mapped as landmarks (mapping/landmarks.py), saved with the map, and usable as coarse
# position cues. One mounted above the camera (CAMERA_HEIGHT_CM), like a wall clock, a sink or a tv on a stand, has its
# box bottom above the horizon, so it gets no range: boxed, not mapped, never mapped at a wrong range.
OBJECT_ANCHOR_LABELS = (
    "refrigerator", "oven", "toilet", "bed", "couch", "dining table", "potted plant", "clock", "sink", "tv",
    "microwave",
)
# Temporary: things that move, standing on the floor. Session-only marks like people (mapping/person_marks.py):
# cleared once the camera looks at the spot again and they are gone. People and dogs are PERSON_MAP_LABELS.
OBJECT_TEMPORARY_LABELS = (
    "chair", "cat", "bird", "bicycle", "suitcase", "backpack", "handbag", "umbrella",
    "teddy bear", "sports ball", "skateboard", "baseball bat", "baseball glove", "tennis racket", "frisbee",
)
# Seen only: small things that move and sit on tables, counters and shelves. Boxed on the stream, not mapped (a table
# lower than the camera would give a wrong floor range).
OBJECT_SEEN_LABELS = (
    "toaster", "laptop", "keyboard", "mouse", "remote", "cell phone", "book",
    "vase", "scissors", "hair drier", "toothbrush", "tie", "bottle", "wine glass", "cup", "bowl", "fork", "knife",
    "spoon", "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake",
)
# Detect and map all of the above. On by default; tools/landmark_score.py scores a class on this camera's frames.
# Not in COCO: piano, shoes, door, stairs, cabinets.
OBJECT_MAP_ENABLE = os.environ.get("OBJECT_MAP_ENABLE", "1").strip() not in ("0", "false", "False")
# Object landmarks (mapping/landmarks.py, Documentation/LOCALIZATION_PLAN.md §3; REQUIREMENTS PER-1). With
# OBJECT_MAP_ENABLE these are OBJECT_ANCHOR_LABELS (resolved at the end of this file); without it, only the classes
# set here.
LANDMARK_LABELS: tuple = ()
# Score bar for every object class without its own DETECT_MIN_SCORES entry.
OBJECT_MIN_SCORE = 0.5
LANDMARK_FILE = "landmarks.json"      # in MAP_DIR, with the map
LANDMARK_ASSOC_CM = 80.0              # a sighting merges into the nearest same-label landmark this close
LANDMARK_MIN_SIGHTINGS = 3            # sightings before a landmark is drawn or used for a fix
LANDMARK_MAP_MAX_SIGMA_CM = 30.0      # sightings are mapped only on a pose trusted this well...
LANDMARK_FIX_ENABLE = False           # ...and, on a less certain pose, give a position fix instead
LANDMARK_FIX_SIGMA_CM = 60.0
LANDMARK_FIX_MIN_INTERVAL_SEC = 5.0   # consecutive frames of one object are not independent fixes
# The vision process runs the detector on every frame in modes that already use it (security, halloween,
# watch, all), and on every frame elsewhere when the Coral runs it (~12-16 ms). On the CPU (~147 ms on a
# Pi 4) other modes get it at most this often; 0 = Coral only. Line follow skips the CPU pass: a 150 ms
# stall in its loop costs steering.
PERSON_MAP_CPU_HZ = 1.0
PERSON_MAP_CPU_SKIP_MODES = ("line",)
PERSON_MAP_FILE = "maps/people.json"  # outside MAP_DIR so `robo map --save` never snapshots it
# Range from the box's bottom edge (the feet) projected onto the floor from CAMERA_HEIGHT_CM.
PERSON_MAP_MIN_RANGE_CM = 50.0
PERSON_MAP_MAX_RANGE_CM = 450.0  # past this the feet are < ~4 deg below the horizon; 1 px ~ 5%+ range
PERSON_MAP_FEET_MARGIN_PX = 6     # box bottom this close to the frame edge = feet cut off, no range
PERSON_MAP_MIN_DEPRESSION_DEG = 2.0
# Gates on the camera's aim at the frame's capture instant: detection age, chassis turn rate, and head
# motion over the window before capture. A rejected frame neither marks nor clears.
PERSON_MAP_MAX_AGE_SEC = 0.5
PERSON_MAP_MAX_YAW_RATE_DPS = 30.0
PERSON_MAP_MAX_HEAD_CHANGE_DEG = 3.0
PERSON_MAP_MOTION_WINDOW_SEC = 0.3
# 8x8 cross-check: where the box overlaps the 8x8's view and the 8x8 has a fresh, valid reading, a range
# that disagrees by more than this fraction drops the sighting (something in front, or the feet hidden).
PERSON_MAP_TOF_CROSSCHECK = True
PERSON_MAP_TOF_DISAGREE_FRAC = 0.35
PERSON_MAP_TOF_MAX_AGE_SEC = 1.0
# One INFO line per detection with the raw numbers (box, feet row, pitch, bearing, range) -- for checking
# range against a tape measure. Off by default: with a Coral that is up to 10 lines/s per person.
PERSON_MAP_LOG_SIGHTINGS = False
# Mark bookkeeping (mapping/person_marks.py).
PERSON_MAP_ASSOC_CM = 75.0          # a sighting this close to a same-label mark updates it
PERSON_MAP_SMOOTH_ALPHA = 0.5       # weight of the new sighting when updating a mark's position
PERSON_MAP_CLEAR_FOV_MARGIN_DEG = 4.0  # a mark must be this far inside the frame edge to count as looked at
PERSON_MAP_CLEAR_MISSES = 5         # consecutive looked-at-but-not-seen checks before clearing...
PERSON_MAP_CLEAR_MIN_SEC = 1.0      # ...spanning at least this long
PERSON_MAP_PROTECT_MARGIN_DEG = 3.0  # an unrangeable sighting protects marks within its box +/- this
PERSON_MAP_OCCLUDER_PROB = 0.65     # a map cell above this blocks the view of a mark behind it...
PERSON_MAP_OCCLUDER_IGNORE_CM = 40.0  # ...except near the mark itself (the 8x8 maps a standing person)

# The vision reader thread keeps native frame consumption independent of slow detector passes.
# Its priority stays below the daemon bus thread; detector work remains on CFS/nice.
VISION_CAPTURE_RT_PRIORITY = 5

# Scheduling. This is the half of the migration that the previous nice/switch-interval attempt could
# not reach: once a workload is in its own process, kernel priority actually governs it, because the
# contention is for a CPU rather than for the GIL.
#
# Verified on robot1 2026-08-02: RLIMIT_RTPRIO=95 (so SCHED_FIFO works from the user unit with no
# root and no unit-file change), RLIMIT_NICE=39, 4 cores, no isolcpus (isolcpus=3 was added later, on
# 2026-08-25, and is set on robot1 and robot2 -- see hardware/HARDWARE.md), sched_rt_runtime_us=950000
# (the safety valve that stops a runaway RT loop wedging the box), kernel PREEMPT but NOT PREEMPT_RT
# -- so expect a much shorter tail, not a bounded worst case.
PROC_SCHED_ENABLE = True
PROC_MAIN_CPUS = (0, 1, 2)     # navigation + state machine: everything except the sensor core
PROC_WORKER_CPUS = (0, 1, 2)   # wake-word, mapping, vision: explicitly kept OFF the sensor core
PROC_MAIN_NICE = -5
PROC_WORKER_NICE = 5

VL53L5CX_ENABLE = True
# Fail-closed age limit for the forward safety gate (navigation/controller.py). A proximity sample
# older than this stops forward motion instead of authorising it: before 2026-08-01 there was no age
# check, so a cached FLOOR reading (~22cm = "clear") could keep a robot driving at a wall.
#
# MEASURED 2026-08-01, and the number is worse than the nominal rate suggests. Poll is 20Hz (50ms),
# but under motion the observed sample age reaches 300-330ms -- ~6x nominal. A first attempt at
# 0.30 sat exactly on that peak and fired 48 times in 15 minutes with no obstacle present, which
# made forward jog stutter (stop -> keepalive resubmits -> drive -> stop).
#
# So be honest about what this threshold buys: at 0.50 it catches a DEAD or hung sensor thread,
# which was the actual hole (missing data used to read as "no hazard"). It does NOT protect against
# sampling jitter -- at ~15cm/s, 0.5s of blind travel is ~7.5cm, most of the ~10cm standoff these
# sensors give. Closing that gap needs a higher effective proximity rate under motion, not a tighter
# threshold here. Tightening this number without fixing the rate just reintroduces the stutter.
PROXIMITY_MAX_AGE_SEC = 0.50
# Floor-sensor faults: a floor sensor that fails to read, drops out of the sample, or goes older than
# PROXIMITY_MAX_AGE_SEC. Three tiers:
#   - shorter than FLOOR_SENSOR_GLITCH_SEC (~3 polls at 20 Hz): ridden out on that side's last good
#     reading (drivers/hazard.FloorGlitchFilter), as the Python backend's per-sensor cache did;
#   - longer: movement pauses -- the motion thread brakes and holds the active move
#     (navigation/controller.py) -- and resumes once the sensor reads
#     again (the daemon resets a failing sensor within ~1 s);
#   - not back within FLOOR_SENSOR_RECOVER_SEC: the floor-sensor watchdog (navigation/floor_watchdog.py)
#     ends the behavior, says "floor sensor error", and motion commands are refused
#     (robot_support.require_motion_ok) until both have read cleanly for FLOOR_WATCHDOG_CLEAR_SEC.
# Startup grace: the watchdog arms on the first clean reading, or after
# FLOOR_WATCHDOG_STARTUP_GRACE_SEC so a pair that never comes up is still reported.
FLOOR_SENSOR_GLITCH_SEC = 0.15
FLOOR_SENSOR_RECOVER_SEC = 5.0
FLOOR_WATCHDOG_ENABLE = True
FLOOR_WATCHDOG_POLL_HZ = 50.0
FLOOR_WATCHDOG_CLEAR_SEC = 1.0
FLOOR_WATCHDOG_STARTUP_GRACE_SEC = 20.0
# Cliff threshold: a floor reading AT OR BEYOND this is an edge. Lower = more sensitive = detects a
# drop sooner. Shared by the motion gate, scan's edge handling (navigation/runtime.py), the mapping
# edge threshold (robotmain.py) and the web floor readout -- changing it is NOT display-only.
#
# History, 2026-08-01, all in one session: 40 -> 30 -> 34.
#   40  the floor had to fall away a long way before being called an edge.
#   30  too tight, and it failed on hardware exactly as predicted: ACCELERATION PITCHES THE NOSE UP,
#       which swings these 45deg-down sensors toward the horizon and stretches the reading. Real
#       cliffs were reported on flat floor while driving.
#   34  current. Chosen for pitch headroom, not for the static floor distribution.
#
# The static numbers alone will mislead you here: measured floor was median 23.6cm / p95 27.3cm
# (n=2864, ~25 min mixed idle and driving), which makes 30 look like it has 2.7cm of margin. It does
# NOT, because the worst case is not a noisy sample, it is a TRANSIENT GEOMETRY CHANGE under
# acceleration. Any future retune must be validated while driving, not at rest.
#
# Shared by the motion gate, scan's edge handling (navigation/runtime.py), the mapping edge
# threshold (robotmain.py) and the web floor readout -- changing it is NOT display-only.
PROXIMITY_EDGE_DISTANCE_CM = 34.0
PROXIMITY_EDGE_BACKUP_IN = 2.0
PROXIMITY_EDGE_TURN_DEG = 55.0
# Widened 15 -> 60 on 2026-08-04 (operator), so a hazard turn is 55-115 deg rather than 55-70. The
# randomness exists so robo does not retrace an identical path out of the same obstacle; a wider
# spread means a repeat encounter is far less likely to end up pointing the same way twice.
PROXIMITY_EDGE_TURN_RANDOM_DEG = 60.0
PROXIMITY_LEFT_FORWARD_CM = 5.0
PROXIMITY_LEFT_LATERAL_CM = 5.0
PROXIMITY_RIGHT_FORWARD_CM = 5.0
PROXIMITY_RIGHT_LATERAL_CM = -5.0
PROXIMITY_SENSOR_PITCH_DOWN_DEG = 45.0
# Was 5.0; dropped to 1.0 so the web UI's map viewer (web/server.py, polls /map at 1Hz)
# actually shows the map being drawn rather than refetching the same 5s-stale PNG four times
# out of five. (2026-08-05)
SCAN_MAP_SAVE_EVERY_SEC = 1.0
# How much nearer one floor sensor must read than the other before a hazard or stuck turn trusts it to pick a
# turn direction. Below this the two are effectively tied and the caller's default stands -- a
# coin-flip difference is worse than a consistent default. The sensors sit +-5 cm either side of
# centre and read ~22-25 cm on open floor, so 3 cm is well outside their normal spread.
SCAN_TURN_AWAY_MIN_DIFF_CM = 3.0
# --- corner escape (rewritten 2026-08-03) -------------------------------------------------------
# WHY THIS EXISTS. The chassis is a 7.5 x 11.5 in rectangle (ROBOT_WIDTH_CM / ROBOT_LENGTH_CM). An
# in-place spin rotates about the chassis CENTRE, so the corners sweep a circle of radius
# half-diagonal = sqrt(3.75^2 + 5.75^2) = 6.86 in, while the body itself is only 3.75 in half-width.
# A free in-place spin therefore needs ~3.1 in of SPARE clearance on every side. Backing up 2-3 in
# and spinning cannot deliver that: straight reverse creates ZERO lateral clearance, so a side flush
# to a wall stays flush and the spin binds on the corner that swings into it.
#
# THE SEQUENCE, and it is deliberately short (operator decision 2026-08-03):
#   1. reverse ESCAPE_BACKUP_IN in ONE continuous move -- make room
#   2. pan the 8x8 across ESCAPE_SECTOR_PAN_DEG and score the open directions
#   3. drive ONE forward arc toward the most open side
#   4. blocked or no rotation? one arc the other way, then give up and ask for help
#
# WHAT THIS REPLACED, and why the history matters. The previous version was a five-stage ladder
# (clearance reverse -> sector scan -> alternating reverse/forward near-pivot arcs -> rock to break
# friction -> give up), up to ESCAPE_MAX_ROUNDS=3 rounds of ESCAPE_ARC_MAX_ITERS=10 cycles, with
# adaptive leg-dropping and direction flipping. Measured over several scans on 2026-08-03 it never
# used that machinery: every success landed at round 1 or 2 within 2-4 cycles, and the rock and
# give-up stages only ran when something else was broken. The alternation existed because robo
# CANNOT SENSE WHICH SIDE IS PINNED (floor sensors point down and forward; the pan servo clamps to a
# front arc), so it discovered the geometry by trying legs and scoring them on the IMU.
#
# ⚠️ THE RISK THAT TRADE TAKES, stated so it is not rediscovered by surprise: the record has BOTH
# geometries. 2026-07-30, a left-flush wedge was freed by FORWARD legs after reverse legs came up
# dead (gained -4.8 then +1.2). 2026-08-01, scan-triggered escapes did the opposite -- dropped the
# forward legs and freed themselves on REVERSE ones. A forward-arc-only escape covers the first
# case directly. It covers the second only if the 12 in reverse in step 1 creates the room that the
# alternating legs used to manufacture a bite at a time. If escapes start failing on one particular
# geometry, that is the thing to suspect first, and the fix is a reverse-arc fallback, not more
# forward travel.
#
# THE IMU IS ACCURATE and it is the only sensor that can tell "the chassis rotated" from "the wheels
# turned" -- a bound spin still slips the tracks, so the encoder-terminated spin reports success
# having never rotated the chassis. Commanded 360 deg with the chassis FREE measured 358.8 deg
# (99.7%). NEVER calibrate the IMU against a wedged robot: a wedged chassis genuinely is not
# turning, so every reading looks like the IMU under-reporting. That trap cost a full session.
ESCAPE_ENABLE = True

# Detection. Wedged = "the wheels turned but the chassis did not rotate". Only the IMU can see this.
# The hazard-thrash detector (3 hazard stops in a window while the map pose barely moved) was
# REMOVED 2026-08-03 by operator decision. It had been the dominant trigger -- 3 of 4 escapes in the
# last scan -- so expect escapes to fire considerably less often now, and to fire only on direct
# evidence of a wedge rather than on a pattern of hazard stops.
ESCAPE_SPIN_BIND_FRACTION = 0.5        # spin achieving < this x commanded deg (per IMU) => wedged
ESCAPE_SPIN_BIND_MIN_CMD_DEG = 20.0    # ignore the test below this commanded angle (noise floor)
# The spin must have COMPLETED at least this fraction of its commanded travel before a bind check
# is willing to call it a wedge. A wedge shows the encoder reaching FULL target while the IMU sees
# nothing -- the tracks slipped through the whole move. A spin that stalled short means the wheels
# did not turn either, which is torque or traction, not geometry. Added 2026-08-04 after an escape
# fired on a spin that reached 0.930 of 4.035 in (23%) with the ramp assist maxed: robo had just
# driven into a wall. Recommended in AGENTS.md on 2026-08-01 and not built until it bit.
# Consecutive spin binds before escape runs. ONE bind is not a wedge: robo driving into a wall
# reads exactly like one, and so does a turn the motors could not complete on carpet -- both fired
# false escapes on 2026-08-04. A wedge is what REPEATS. Requiring a streak separates the two without
# needing to tell them apart in a single reading, which is not possible from the encoder: against a
# wall the tracks are HELD rather than slipping, so travel is tiny for a stall and a wedge alike.
# Any spin that really turns the chassis clears the streak.
ESCAPE_SPIN_BIND_STREAK = 5
ESCAPE_IMU_MAX_AGE_SEC = 0.50          # older IMU sample => skip the bind test, do NOT guess
ESCAPE_COOLDOWN_SEC = 12.0             # after an escape, don't re-trigger for this long

# Step 1: clearance reverse. ONE continuous move, raised 8 -> 12 in on 2026-08-03 so a single
# forward arc has room to work; the old value was chunked into 3 in pieces purely so the drive stall
# guard caught a blocked reverse within one chunk, and the stall guard covers the whole move anyway.
# ⚠️ SAFETY, stated per rule 6: this is the UNGUARDED leg and it is now 50% longer. Both proximity
# sensors face FORWARD and pitch down, so all 12 in is driven blind, and nothing but this constant
# bounds it. It is a HARD CAP -- the move never repeats within one escape, and at most twice per
# escape (once per direction attempt) it does not.
ESCAPE_BACKUP_IN = 12.0
ESCAPE_BACKUP_SPEED = 0.8
# The RETRY does not back up again (operator, 2026-08-04). A second 12 in reverse just digs further
# out of the room robo already made, and after the first arc it is pointed somewhere new -- so the
# retry drives FORWARD until something stops it, then re-scans and arcs the other way. This is a cap,
# not an expectation: the move is gated (robotDriveDistance arms the proximity and overhead guards)
# so ending early in stopped_for_safety is the normal outcome, not a failure. It also means the
# retry uses the GUARDED direction, where the reverse it replaced was blind.
ESCAPE_RETRY_FORWARD_IN = 24.0
# If that retry drive covered at least this much before meeting something, the escape ends as
# RELOCATED rather than as a give-up: robo is at a different obstacle now, which is a new problem,
# not evidence that it is beyond help. It does not announce "I am stuck", the behavior keeps running,
# and the consecutive-failure count resets. Roughly half a robot length -- far enough that the thing
# it hit cannot be the thing it started against. (Operator, 2026-08-04.)
ESCAPE_RELOCATED_IN = 6.0
# ...unless an arc showed the tracks turning freely: a full-length arc (no safety stop, IMU trusted) whose encoders
# turned at least ESCAPE_FREE_SPIN_MIN_ENC_DEG while the gyro saw under ESCAPE_FREE_SPIN_MAX_IMU_DEG did not move the
# chassis, so the retry's encoder travel is not evidence of relocation either. 2026-10-23, robot on a block: arcs read
# enc 150-166 deg / imu 0.0-0.1 deg and each escape still "relocated 23.5 in", twice, instead of giving up.
ESCAPE_FREE_SPIN_MIN_ENC_DEG = 90.0
ESCAPE_FREE_SPIN_MAX_IMU_DEG = 3.0

# Step 2: pick the open direction with the panning 8x8 ToF. Zones are projected to robot-frame
# x/y/z so floor and ceiling returns don't read as open space.
# MUST stay symmetric about 90 AND inside the pan channel's clamp-survival window. drivers/servo.
# servoMove subtracts offsetPan then clamps per-channel (see drivers/servo.py _CLAMP_RANGE) -- a
# requested pan outside that window is silently clamped, biasing every direction choice toward one
# side, fatal for escaping a wedge on an arbitrary side (this bit before, on the old pan servo).
# Pan servo replaced 2026-08-06 (offsetPan 15 -> 45, clamp floor/ceiling now channel-specific, see
# drivers/servo.py). Under the new calibration, 45/135 requested resolve to raw 0/90 -- both well
# inside the validated-safe [-40, 130] pan clamp -- so no change was needed here, but re-check this
# comment's math against drivers/servo.py before touching either value again.
# Forward and 45 deg either side of it: these did not move in the 2026-10-31 re-numbering.
ESCAPE_SECTOR_PAN_DEG = (45.0, 90.0, 135.0)
# Tilt the head DOWN for the sector sweep (2026-08-04). At CAM_HOME_TILT_DEG the 8x8 is aimed
# forward and the measured table above says "the floor is not usefully in frame" -- nearest return
# 68 cm -- so a low box right in front of a cornered chassis is invisible. 142 was measured clear at
# 35.4 cm with zero self-view zones; 145 also reads clear from ~34 cm, and 160 sees the robot's own
# chest (21 self-view zones, enough to false-trigger the overhead guard). Staying at 142 keeps a
# margin from that cliff.
#
# ⚠️ That 2026-08-04 self-view check was done facing FORWARD (pan=90) -- it never covered the sector
# sweep's own OFF-AXIS pans (45/135), and those are not clear at 142. Confirmed live 2026-08-17 via
# the video+ToF overlay: at pan=135 ("left"), tilt 142 and 136 both frame a mounting bolt/standoff on
# the chassis at 0-1 cm, landing in 7-8 zones -- just above _score_sector's <4-zone sentinel, so it
# reads as a confident close reading rather than getting discarded. That is what was making
# choose_direction() see the left sector as blocked (4.0-4.1 cm, 7-8 zones) run after run, in rooms
# where the operator confirmed left was actually clear. 130 and 124 were both confirmed bolt-free at
# the same pan. Lowered to 124 for margin -- an interim software mitigation (operator decision,
# 2026-08-17) pending a mechanical fix to the camera/ToF mount, which is not perfectly centered.
# Do NOT raise this back toward 142 without re-checking the off-axis pans on hardware, not just
# forward.
# ⚠️ Only safe because the LIVE angle is now threaded into the projection (mapping.sweep.
# sensor_elevation_deg). Tilting down while the projection assumes the home angle puts every hit
# ~40 deg out, which is what made two floor boxes score the same as the floor. scan_sectors restores
# the tilt in a finally -- leaving the head down silently breaks the forward overhead guard.
# Every tilt in the comments around here is in the old numbering (HEAD ANGLE NUMBERING below):
# subtract 10. 124 there is 114 now.
ESCAPE_SECTOR_TILT_DEG = 114.0
# ⚠️ SAME FAILURE CLASS RECURRED 2026-09-10 after the operator rebuilt the pan/tilt mechanism --
# confirmed live by operator observation (corner escape arced INTO a known wall, twice, while the
# sector scan itself read that side as open) and then isolated empirically: stepping tilt down
# from 124 one/few degrees at a time via `robo cam set <pan> <tilt>` while the operator watched
# the 8x8's physical view at both ESCAPE_SECTOR_PAN_DEG extremes (45 and 135) found 107 still
# clear, 105 confirmed floor on both sides -- so the REBUILT mount's safe tilt ceiling is lower
# than the 2026-08-17 fix's 124, not just wrong at 142 any more. This is a MECHANICAL limit of the
# current mount, not a software bug -- operator plans to rework it for a better angle. Until then,
# AUTONOMOUS_TILT_MAX_DEG below caps every autonomous downward-tilt sweep (this one and the
# map/explore/goto hazard sweeps) at 105, applied at each call site rather than overwriting this
# constant, so 124 stays on record as the value to try again once the mount is reworked.
AUTONOMOUS_TILT_MAX_DEG = 95.0   # 105 in the old numbering
# 2026-08-28: scan_sectors()'s four servo moves switched from servoMove() (smooth 1deg/20ms sweep)
# to servoJump() (one instant write) -- same fix shape, same reason, as MAP_HAZARD_SWEEP_STEP_DEG's
# 2026-08-26 comment above and drivers/servo.py's servoJump docstring: a sector scan is an
# autonomous diagnostic sweep nobody is watching for smoothness, and the smooth sweep was paying
# for it in real I2C bus-lock acquisitions -- measured live 2026-08-28, a single scan_sectors() call
# (tilt down + 3 pans + tilt/pan restore) issued 200+ individual servo_move bus commands, sustained
# throughout a `robo scan` run and directly showing up as elevated IMU rd under bus contention.
# A jump still needs REAL time to physically travel before the next 8x8 frame is trustworthy --
# unlike the smooth sweep, where by the time SWEEP_SERVO_SETTLE_SEC's sleep starts the servo has
# already covered all but its last 1deg step. This is therefore a SEPARATE, larger settle window
# than SWEEP_SERVO_SETTLE_SEC (0.20s), not a replacement for it -- that constant is shared with
# mapping/sweep.py's fine-grained smooth stepping, which this change does not touch.
# 0.35s is an ESTIMATE (no full-swing servo slew-rate measurement exists in this repo yet), sized
# for the worst case here (a 90deg pan leg, 45->135) with margin over a typical hobby servo's
# unloaded full-swing time. Re-tune from real sector-scan clear_cm/zones readings if a jump-then-read
# looks like it's scoring mid-motion (unstable zone counts run to run at the same physical sector).
ESCAPE_SECTOR_SERVO_SETTLE_SEC = 0.35
# A pre-filter on "worth trying", not a verdict -- the arc itself is what proves the space is usable.
# Lowered 35 -> 10 on 2026-08-03: wedged in a corner robo must use every scrap of space, and 35 was
# dismissing sectors it could have driven (it gave up at best_clear_cm=34.1 against a 35.0 gate).
ESCAPE_SECTOR_MIN_CLEAR_CM = 10.0
ESCAPE_SECTOR_MIN_HEIGHT_CM = 8.0      # same band as SCAN_OVERHEAD_*: what can actually hit us
ESCAPE_SECTOR_MAX_HEIGHT_CM = 42.0
# What a sector scores when NOTHING is in the strike band. A SENTINEL, not a measurement: it shows
# up precisely when the zone count is tiny, and it means "found nothing to hit", not "measured
# 150 cm". Given its own constant 2026-08-04 -- escape was borrowing SWEEP_MAX_RANGE_CM, which is a
# SLAM map-building range cutoff with an unrelated job, so retuning the map would have silently
# moved escape's idea of "wide open". Same value as before, so behaviour is unchanged.
ESCAPE_SECTOR_OPEN_SENTINEL_CM = 150.0

# Step 3: ONE forward near-pivot arc toward the chosen sector. turn_bias is the inner-track speed
# fraction; near-zero is effectively a pivot about the inner track -- maximum rotation per inch of
# outer travel and the smallest swept envelope. Measured 2026-07-30: at bias 0.15 the inner track
# still ran ~43% of the outer, wasting turn rate exactly when clearance is scarcest; 0.05 puts it at
# ~0.04 PWM, under its stall floor.
# NOT exactly 0.0: the bias SIGN selects the inner side and +0.0 == -0.0 compares equal, so a zero
# magnitude silently loses the direction (_arc_track_speeds reads the sign bit via copysign).
ESCAPE_ARC_TURN_BIAS = 0.05
ESCAPE_ARC_SPEED = 1.0
# Pause between the sector sweep and the arc, so the proximity stream can produce a fresh sample.
# The sweep moves the pan/tilt servo, which is on the SAME I2C bus as the proximity sensors and is
# the known scan-time blocker -- ask the forward gate too soon and it fails closed with
# reason=proximity_stale even though the sensor is perfectly healthy. Measured 2026-08-04: proximity
# runs at ~20 Hz with a worst gap near 55 ms, so 0.25 s is several samples of margin.
ESCAPE_ARC_SETTLE_SEC = 0.25
# How much outer-track travel buys how much rotation. MEASURED 2026-08-03 across six escape arc legs
# on carpet: 7.1 in -> 33.9 deg, 8.3 in -> 40.6 deg, 5.0 in -> 23.0 deg, i.e. 4.6-4.9 deg/in. The arc
# length is derived from this and ESCAPE_TARGET_TURN_DEG rather than being a fixed number, so
# retuning the turn target does not silently under-drive the arc.
# ⚠️ Re-measure on a different surface. Pile friction is in this number.
ESCAPE_ARC_DEG_PER_IN = 4.8
# Raised 70 -> 90 on 2026-08-04 (operator): a 70 deg turn was leaving robo still angled toward the
# corner it just left. The arc length is derived from this, so raising it lengthens the arc rather
# than just moving the pass mark: 90 / 4.8 = 18.8 in of outer track, up from 14.6.
ESCAPE_TARGET_TURN_DEG = 90.0          # total heading change that counts as "pointed somewhere new"
# Clamps on the derived length. The max is what bounds forward travel per escape; the arc is
# proximity/overhead gated (safety=True on forward), so an over-long arc costs a safety stop rather
# than a collision, but it still translates the chassis and that is what this bounds.
ESCAPE_ARC_MIN_IN = 4.0
# Raised 18 -> 22 alongside the 90 deg target. At 18 the cap would have CLIPPED the derived length
# (18.8 in) and quietly capped the turn near 86 deg, which looks like the target simply not being
# met. Keep this above ESCAPE_TARGET_TURN_DEG / ESCAPE_ARC_DEG_PER_IN or the target is unreachable.
ESCAPE_ARC_MAX_IN = 22.0
# ...and never further than the space the 8x8 actually measured ahead in that direction.
ESCAPE_ARC_CLEAR_FRACTION = 0.6

# Step 4: success, and giving up. Success = the arc COMPLETED (no safety stop, no stall short of
# target) AND the IMU confirms this much real rotation. The arc is its own evidence: a completed
# forward arc that really turned the chassis has both translated away from the obstacle and pointed
# robo somewhere new, which is exactly what the separate verify leg used to prove.
#
# Lowered 0.7 -> 0.5, 2026-09-18 (operator directive, live-observed false give-up): the escape's
# own sector scan picked CCW as the most open direction, the CCW arc COMPLETED with no safety stop
# (nothing blocked it) and genuinely rotated 39.5deg of a 80.2deg-expected arc (49% -- real,
# trusted-IMU rotation, just short of the old 0.7 bar), so the ladder called it "not escaped" and
# fell through to trying CW instead -- which the scan had already ranked less open and immediately
# hit an obstacle -- then gave up entirely and announced stuck, even though the robot had genuine
# room and was already turning the correct way. Operator: "50% of the target arc, call it a
# success. Then normal random obstacle avoidance kicks in" -- an unblocked arc that achieved
# roughly half its expected rotation has already proven the direction is open and pointed robo
# away from the corner; the behavior's own replan (or hazard turn-away) finishes the job from there,
# not another escape-ladder arc.
ESCAPE_SUCCESS_TURN_FRACTION = 0.5   # fraction of ESCAPE_TARGET_TURN_DEG that counts as escaped
ESCAPE_GIVE_UP_SPEAK = True          # announce, allStop, and drop the behavior to idle
# Consecutive escapes that failed to hold before robo stops asking and asks for help. "Gives up and
# asks for help" is frequently the CORRECT outcome, not a failure to tune away (safety rule 6).
ESCAPE_MAX_CONSECUTIVE_FAILURES = 2
# ...but only counted when robo is genuinely still in the same place. Measured 2026-08-03: an escape
# verified itself with a real 3.37 in move into 105 cm of open space, robo drove off, bound again
# 11 s later somewhere else, and the failure counter charged that to the previous escape and forced
# a give-up while it was winning. A bind after robo has TRAVELLED this far from where the last
# escape ended is a NEW wedge, so the counter resets.
ESCAPE_REBIND_TRAVEL_RESET_IN = 12.0

# Encoder / odometry base
# Largest per-sample wheel movement the motion estimator will believe. Anything larger is a
# re-baseline (reset_encoder_zero) or a bad read, not travel. At 50 Hz and ~10 in/s top track speed
# a real step is ~0.2 in, so this is an order of magnitude of headroom.
# Added 2026-08-04: the estimator only detected a reset on an EXACT (0,0) tick reading, which almost
# never lands because the encoder keeps sampling while robo moves. A missed reset fed the entire
# accumulation into one delta -- a commanded 2 in backup logged travel_in=-41.791 -- and that goes
# straight into the map pose.
ENCODER_MAX_SAMPLE_DELTA_IN = 3.0
ENCODER_FAULT_MOVING_MIN_IN = 2.0
ENCODER_FAULT_STUCK_MAX_IN = 0.5
ENCODER_FAULT_ARM_SEC = 1.0
ENCODER_ODOMETRY_TRACK_WIDTH_CM = 15.24  # 6 in centerline-to-centerline

# --- PMW3901 optical flow (Documentation/OPTICAL_FLOW_PLAN.md) ---
# The sensor itself is switched in the robot's robosense TOML ([optical_flow] enable). With it off, or on
# but not answering, there is no flow data, nothing below has any effect and odometry runs on the
# encoders. The motion estimator always reports flow travel next to encoder travel while flow data is
# good; OPTICAL_FLOW_ODOMETRY decides whether the pose's travel comes from it.
OPTICAL_FLOW_ODOMETRY = False  # True: travel from the flow sensor while its data is good, encoders otherwise
# counts -> distance: counts * RAD_PER_COUNT * HEIGHT_CM * SCALE. RAD_PER_COUNT is the lens (42 deg over
# 35 px) at the chip's ~10 counts per pixel (the Crazyflie scales its flow by the same 0.1, FLOW_RESOLUTION);
# a measured drive on robot1 gave 0.00219. It also converts the IMU's rotation into counts.
OPTICAL_FLOW_RAD_PER_COUNT = 0.00205
OPTICAL_FLOW_HEIGHT_CM = 4.0  # lens to floor; measure on the robot
OPTICAL_FLOW_SCALE = 1.0      # calibrate: measured distance / reported distance over a known straight drive
# Which sensor axis reads robot-forward and robot-left motion, and its sign: ("dx" | "dy", +1.0 | -1.0).
OPTICAL_FLOW_AXIS_FORWARD = ("dx", 1.0)
OPTICAL_FLOW_AXIS_LEFT = ("dy", 1.0)
# Sensor position relative to the spin centre (robot frame, cm): a turn moves an off-centre sensor over
# the floor by yaw x offset, which is taken out so a spin in place does not read as travel.
OPTICAL_FLOW_OFFSET_FORWARD_CM = 0.0
OPTICAL_FLOW_OFFSET_LEFT_CM = 0.0
# Degrees a straight forward drive reads to the robot's left on the sensor (sideways counts / forward counts, as an
# angle) when it is turned slightly on its mount; the counts are rotated back by this. Uncorrected, 1 degree turns
# 1.7% of all travel into sideways drift.
OPTICAL_FLOW_MOUNT_YAW_DEG = 0.0
# Surface quality band (squal is the chip's feature count, 0-255): flow stops carrying travel on a sample below
# MIN_SQUAL and takes it back only at RESUME_SQUAL or more, so squal hovering near one value does not switch the
# travel source back and forth.
OPTICAL_FLOW_MIN_SQUAL = 50
OPTICAL_FLOW_RESUME_SQUAL = 60
OPTICAL_FLOW_MAX_AGE_SEC = 0.1  # newest flow sample older than this: flow data is not good, encoders carry travel
# Staleness threshold for the web readout and the combined sensors log line. Generous relative to
# BATTERY_POLL_HZ (multiple missed polls, not one) because nothing here is safety-critical the way
# proximity/floor staleness is -- a slightly-stale battery reading is a cosmetic problem, not a
# collision risk, so there's no reason to flicker "--" on an ordinary single missed cycle.
BATTERY_STALE_SEC = 6.0

# --- battery-based safety behavior, added 2026-08-13 --------------------------------------------
# Percent here is the NiMH curve above (BATTERY_SOC_CURVE_PER_CELL, since 2026-10-14); the
# voltages quoted in the rest of this comment are from the older linear map. But
# because the discharge curve is flat-then-cliff (see BATTERY_VOLTAGE_EMPTY_V above), the two
# percentages below are only ~0.155V apart (10.81V vs 10.655V on this pack, recomputed 2026-09-10
# for the 13.0V -> 13.6V FULL_V change -- was 0.125V/10.75V/10.625V on the narrower 2.5V span) --
# once the cliff starts there may be very little time between "refuse commands" and "shutdown".
# Don't treat the gap between them as a reliable warning window.
BATTERY_REFUSE_COMMANDS_PERCENT = 10.0  # at/below: refuse any motion command, speak "battery low"
BATTERY_SHUTDOWN_PERCENT = 5.0          # at/below: force-stop motors and `sudo systemctl poweroff`
# A drive that keeps stalling while the pack reads at/below this is a battery too weak to turn the wheels, not a
# stuck robot: every behavior that would say "I am stuck" (explore and scan's route driver, corner escape, dock,
# follow-me) says "Battery too low to move" instead (robot_support.stuck_message). Explore and scan go by the
# lowest reading over the run of stalls, because the pack recovers between them.
BATTERY_TOO_LOW_TO_MOVE_PCT = 20.0
BATTERY_SHUTDOWN_ENABLE = True           # re-enabled 2026-09-24: an overnight full discharge (return-home
# faulted on an unrelated stall, so the pack ran all the way down) hard-rebooted the Pi from power
# loss instead of shutting down cleanly -- exactly the outcome this flag exists to prevent.

# Phone alerts for a draining battery (tools/hw_alerts.py posts them to ntfy) at the existing thresholds, whether or not
# their actions are enabled: `battery alert: low` at BATTERY_RETURN_HOME_PCT after BATTERY_RETURN_HOME_CONSECUTIVE new
# readings in a row (the return-home rule), `battery alert: critical` at BATTERY_SHUTDOWN_PERCENT on the first reading
# (the shutdown rule; logged before the poweroff on the same tick). Each fires once and re-arms only after the pack
# climbs REARM_PCT above its threshold (it was charged).
BATTERY_ALERT_ENABLE = True
BATTERY_ALERT_REARM_PCT = 10.0

# --- return-to-home (Workstream G, NAV_MAP_UPGRADE_PLAN.md), added 2026-09-10 -------------------
# It is `robo dock` with a battery trigger instead of a CLI command: robotmain.py's per-tick
# check_battery_return_home() preempts into behaviors/dock.py::start_dock -- goto's route to the dock
# tag (DOCK_TAG_ID, not HOME_TAG_ID), then the dock approach (Documentation/DOCKING.md), or the
# approach alone when already near the dock. No second navigator. Deliberately bypasses
# BATTERY_REFUSE_COMMANDS_PERCENT's gate -- that gate only lives in the normal CLI dispatch path
# (robot_support.require_motion_ok), which this trigger never goes through, so the exemption is
# automatic and cannot leak to any other command.
BATTERY_RETURN_HOME_PCT = 20.0          # D-2/D-10: trigger threshold, ABOVE both gates above
BATTERY_RETURN_HOME_CONSECUTIVE = 3     # consecutive low readings required before latching
BATTERY_RETURN_HOME_ENABLE = True       # set False to disable without touching the check
# Neither number above is hardware-measured yet -- P1 (a real discharge curve under load) is the
# plan's own prerequisite for trusting 20% specifically; until then this is a reasonable starting
# guess, same status GOTO_MAX_REPLANS etc. had before Workstream E's own hardware runs.

# Primitive drive tuning
PRIMITIVE_DRIVE_SPEED = 1.0
MOTION_MIN_SPEED = 0.6          # floor for autonomous/behavior motion — never crawl below this
MOTION_MIN_SPEED_MANUAL = 0.3   # floor for manual `robo spin`/`robo drive` — do what's commanded
# Stop allowance: with the 60% duty floor the robot stops being driven ~0.4 in early and still rolls ~1.8 in.
# 0.85 overshot 36 in drives by 1.1-1.3 in; 2.0 (with the ramps below) lands 60 in drives within 0.3 in on hardwood.
PRIMITIVE_DRIVE_STOP_MARGIN_IN = 2.0

# Trapezoidal accel/decel ramp for encoder-terminated drive + spin. Soft-starts (avoids track
# wheelspin on a hard launch) and soft-stops (avoids the skid/coast on a hard brake) to reduce
# slippage on slick floors. Distance-based: accel from MOTION_RAMP_MIN_SPEED up to the commanded
# cruise speed over the first RAMP_UP_IN of travel, cruise, then decel back to MOTION_RAMP_MIN_SPEED
# over the last RAMP_DOWN_IN before target (then the encoder cutoff + brake finish the stop).
# Only engages when cruise > MOTION_RAMP_MIN_SPEED; slower moves run constant. The ramp floor is a
# speed that reliably moves BOTH spin and drive (0.3 stalls an in-place spin), independent of the
# per-command min_speed. NOTE: enabling this shrinks the spin brake-coast, so
# SPIN_ENCODER_INCHES_PER_DEG must be re-calibrated. - 2026-07-22
MOTION_RAMP_ENABLE = True
MOTION_RAMP_MIN_SPEED = 0.6
# A 1.5 in ramp-up kicked the tracks into slip on hardwood, and a 3 in ramp-down left the robot at ~0.74 duty at
# the stop point, so it ran ~2.5 in past it. Drives only; spins use SPIN_RAMP_*.
MOTION_RAMP_UP_IN = 4.0
MOTION_RAMP_DOWN_IN = 8.0
# Launch / static-friction breakaway (spin). On a high-friction surface (a rug) the ramp's
# low soft-start (MOTION_RAMP_MIN_SPEED=0.6) can't break static friction — the wheels barely
# move and the spin stalls out (avg_abs ~0.4in vs 23in target). While the spin hasn't broken
# free (avg wheel travel < LAUNCH_BREAKFREE_IN), creep the applied current UP over time from
# the ramp floor toward full PWM over LAUNCH_RAMP_SEC, and give it an extended stall window
# (LAUNCH_TIMEOUT_SEC) instead of the normal SPIN_STALL_WINDOW_SEC. Wood breaks free at the
# floor almost instantly, so it exits launch in a blink and the current barely rises above
# 0.6 (no wheelspin/slip — the wood soft-start is preserved). Only the current needed for the
# surface is applied. Chip safety: full PWM is reached at LAUNCH_RAMP_SEC and held only until
# LAUNCH_TIMEOUT_SEC before the stall fault (coast) cuts it, so keep (TIMEOUT - RAMP) short
# (~0.5s) — a long held full-PWM stall is what killed the 2026-07-12 TB6612. - 2026-07-23
# Trapezoidal accel for OPEN-ENDED velocity commands (manual jog fwd/rev/cw/ccw, and any direct
# submit_velocity caller). The MOTION_RAMP_* profile above cannot serve these: it is distance-based
# and needs a known target, which a hold-to-move command does not have. Added 2026-08-01.
#
# ACCEL ONLY, and that is deliberate, not an omission. A velocity command has no scheduled end --
# it ends when the operator releases, the TTL lapses, the hold cap fires or a hazard trips -- so
# there is no point at which a decel leg could be started. Every one of those endings is also a
# stop that must be IMMEDIATE: the deadman is the only thing between a dropped wifi link and a
# runaway, and the safety stop's brake was just fixed for exactly this reason. Do not add a decel
# ramp to this path; it would slow the stop that matters most.
#
# Ramp from the floor to the requested magnitude over the ramp time, scaling both tracks by the same
# factor so the turn ratio (and a spin's opposite signs) is preserved. Skipped when the request is at
# or below the floor, matching _ramp_speed's rule.
#
# DRIVE AND SPIN ARE TUNED SEPARATELY (2026-08-01) because they have different failure modes:
#   spin  - an in-place spin STALLS below ~0.6, so its floor cannot go lower. Both tracks fight each
#           other and there is no forward momentum to help break away.
#   drive - straight drive breaks free far more easily, so it can start lower and ramp longer. That
#           is the setting that kills the jerk on a forward/backward launch, which is the whole
#           point of this feature.
# Drive floor 0.4 is BELOW MOTION_MIN_SPEED (0.6). That is fine here and deliberate -- that clamp
# governs COMMANDED speeds, not a transient the ramp passes through in well under a second. On a
# high-friction surface expect a brief dead spot at the bottom of the drive ramp until it climbs past
# breakaway; shorten VELOCITY_RAMP_DRIVE_UP_SEC if that becomes annoying rather than raising the
# floor, or the jerk comes back.
#
# Side benefit worth knowing: a soft launch reduces the nose-up pitch that false-triggered the cliff
# gate at PROXIMITY_EDGE_DISTANCE_CM=30 -- see that constant's note. A longer drive ramp helps most,
# since straight-line launch is what pitches the nose.
VELOCITY_RAMP_ENABLE = True
VELOCITY_RAMP_DRIVE_MIN_SPEED = 0.4   # forward/backward: low start, this is the anti-jerk setting
# Halved 1.0 -> 0.5 on 2026-08-01 (operator decision). This, not SCAN_FORWARD_SPEED, is what
# actually governs roam speed in a confined space: forward bursts between hazards are only a few
# seconds, so most of each burst is spent climbing this ramp from 0.4, and the commanded ceiling is
# never reached. Raising 0.6->0.8 alone moved measured speed only 2.73 -> 2.93 in/s.
# ⚠️ TWO KNOWN REGRESSIONS TO WATCH FOR, both documented in the block above:
#   1. Launch jerk comes back -- that is what this setting exists to suppress.
#   2. A faster launch pitches the NOSE UP, swinging the 45deg-down proximity pair toward the
#      horizon, which is what false-triggered the cliff gate when PROXIMITY_EDGE_DISTANCE_CM was
#      retuned 40->30->34. Watch for a rise in cliff_* hazard stops on open floor; if they appear,
#      put this back to 1.0 before touching the cliff threshold.
VELOCITY_RAMP_DRIVE_UP_SEC = 0.5      # was 1.0; equal to the spin ramp now
VELOCITY_RAMP_SPIN_MIN_SPEED = 0.6    # an in-place spin stalls below this -- do not lower
VELOCITY_RAMP_SPIN_UP_SEC = 0.5
MOTION_LAUNCH_ENABLE = True
MOTION_LAUNCH_BREAKFREE_IN = 0.3
MOTION_LAUNCH_RAMP_SEC = 1.0
MOTION_LAUNCH_TIMEOUT_SEC = 1.5
# Arc inner-track trim (2026-10-14). The arc used to set the inner track to bias x the outer duty and
# never check it. Hardwood `robo arc` matrix: CCW delivered close to the commanded inner/outer ratio,
# but CW ran 0.50/0.73/0.91 for 0.4/0.6/0.8, so CW arcs under-turned up to 2x. The inner duty is now
# trimmed by KP x (inner_in - |bias| x outer_in), so the TRAVELLED ratio holds the commanded bias.
# Not applied during the launch phase. False = the old open-loop split.
ARC_INNER_TRIM_ENABLE = True
ARC_INNER_TRIM_KP_PER_IN = 0.5   # duty per inch of inner-track distance error

# --- Documentation/BALANCE_PLAN.md Phase 3: jerk-limited decel shaping (2026-09-17) --------------------------
# Slew-rate-limits commanded duty at _apply_drive (motion_dynamics.JerkLimiter) so a duty change
# is no longer an instantaneous step -- see section 1.2: holding theta_eff <= 5deg needs
# a <= 0.86 m/s^2, costing under 0.2s and about a centimetre of stopping distance at this robot's
# top speed. Straight and arc drive only -- SPIN IS EXCLUDED (detected the same way the approach
# governor detects it: opposite-signed wheel speeds), because motion_ramp.trapezoid_speed +
# SpinRampAssist are tuned against real carpet regressions and disturbing them reopens the CCW
# encoder-desync/carpet-stall issues for no gain here.
#
# SCOPE NOTE, tied to the VELOCITY_RAMP_* comment above: this smooths duty changes WHILE a move is
# actively commanding motion through _apply_drive/_apply_corrected_drive (e.g. the ramp-up/ramp-
# down corners MOTION_RAMP_*/VELOCITY_RAMP_* already produce). It does NOT change how any move
# ENDS -- _force_stop_motors() (safety stops, a distance-terminated primitive's own on-target
# short-brake, jog release/allStop) is untouched and stays exactly as immediate as it is today,
# per invariant 3 ("Safety stops are never jerk-limited") and the ACCEL-ONLY reasoning just above
# ("every ending... is also a stop that must be IMMEDIATE... Do not add a decel ramp to this
# path"). Making a commanded stop itself ramp down would mean re-routing those endings through
# _apply_drive instead of _force_stop_motors -- a larger, riskier change this pass does not make.
#
# Default OFF per invariant 5. DECEL_PER_SEC=3.0 (full 1.0->0 in ~0.33s) is the tuned-priority
# rate per the plan ("decel is the priority; accel is cosmetic"); ACCEL_PER_SEC=2.0 (~0.5s ramp,
# matching VELOCITY_RAMP_DRIVE_UP_SEC) is the cosmetic one that comes along for free. Both are
# first-pass, pre-hardware-measurement starting points -- retune once theta_eff is actually
# measured (Documentation/BALANCE_PLAN.md open question #1). Neither rate is slow enough to interfere with the
# already-tuned MOTION_LAUNCH_RAMP_SEC=1.0 carpet-breakaway ramp (a ~0.4/sec climb), so this stays
# a pure backstop for sharper transitions (e.g. _handle_arc, which has no ramp-up of its own today)
# rather than fighting that existing, carpet-validated pacing.
JERK_LIMITER_ENABLE = True      # hardware-validated 2026-09-17 (jog, robo drive/arc/spin, and
# the commanded-stop ramp all confirmed working; measured peak pitch on a full-duty stop dropped
# ~30-60% vs the unramped baseline -- see Documentation/BALANCE_PLAN.md)
JERK_LIMITER_ACCEL_PER_SEC = 2.0
JERK_LIMITER_DECEL_PER_SEC = 3.0

PRIMITIVE_DRIVE_EST_FULL_SPEED_IN_PER_SEC = 4.5
PRIMITIVE_DRIVE_TIMEOUT_BUFFER_SEC = 2.5
PRIMITIVE_DRIVE_TIMEOUT_MIN_SEC = 2.0
PRIMITIVE_DRIVE_TIMEOUT_MAX_SEC = 20.0
PRIMITIVE_DRIVE_STALL_WINDOW_SEC = 0.75
PRIMITIVE_DRIVE_STALL_MIN_PROGRESS_IN = 0.20

# --- manual jog: hold-to-move from the web D-pad or `robo jog` (navigation/jog.py) ---
# Available ONLY in STATE_IDLE. A jog must never override or interrupt a running behavior, so
# unlike `robo drive`/`robo spin` (which preempt to idle) an out-of-state jog is REJECTED, not
# queued: no motion, no state change, the behavior continues. The web buttons grey out to match.
JOG_ENABLE = True
JOG_DRIVE_SPEED = 1.0           # full PWM, by operator decision
JOG_SPIN_SPEED = 1.0
# Deadman. JOG_TTL_SEC is enforced twice: by the navigation controller (hard floor, survives a
# stalled main loop) and by JogController.tick (policy + logging). The browser refreshes every
# JOG_KEEPALIVE_MS, so the TTL is ~2.6 missed keepalives.
JOG_TTL_SEC = 0.40
JOG_KEEPALIVE_MS = 150          # served into the page; keep < JOG_TTL_SEC*1000/2
# Per AGENTS rule 6, state the displacement bound explicitly: JOG_MAX_HOLD_SEC is the ONLY thing
# bounding how far one press travels. At PRIMITIVE_DRIVE_EST_FULL_SPEED_IN_PER_SEC=4.5 and full
# PWM that is ~45 in forward, ~23 in reverse. Nothing bounds a SEQUENCE of presses -- that is the
# operator's job, which is acceptable only because a human is holding the button.
# Raised 4.0 -> 10.0 on 2026-08-01 by operator decision, after the cap was confirmed to fire
# correctly on real motors (it stops and stays stopped while the button is still held). Forward
# still has the forward-facing cliff/obstacle gate, so the longer press is guarded travel.
JOG_MAX_HOLD_SEC = 10.0
# Reverse is UNGUARDED: the cliff/obstacle gate is forward-only (the ToF sensors face forward and
# pitch down), so a held reverse is driving blind. Hence a tighter cap than forward.
# Raised 1.5 -> 5.0 on 2026-08-01, same decision. Be aware what that buys: ~23 in of BLIND reverse
# per press, up from ~7 in. Nothing but the operator's eye is watching that direction.
JOG_REVERSE_MAX_HOLD_SEC = 5.0
# Manual-map tag marking (behaviors/manual_map.py): sample only after the chassis AND head have been
# still this long. Must exceed MARK_TAG_STALE_SEC, so any tags frame the marker accepts was captured
# after the robot stopped, never mid-motion.
MANUAL_MAP_MARK_STILL_SEC = 1.5
# "Still" is MEASURED, not inferred from key release (the chassis coasts after the deadman cuts the
# motors): wheel travel beyond this many inches, or gyro heading beyond this many degrees, since the
# reference sample restarts the settle clock. The reference only advances on motion, so a slow creep
# still accumulates past the threshold.
MANUAL_MAP_MARK_MOVE_IN = 0.05
MANUAL_MAP_MARK_MOVE_DEG = 0.5
MANUAL_MAP_MARK_EVERY_SEC = 1.0   # marker sampling rate while still (it logs one INFO line per tag)
JOG_STALE_SEC = 0.5             # discard jog commands older than this (backlog behind a blocking move)
JOG_LOG_EVERY_SEC = 1.0         # rate-limit for repeated jog/rejection log lines
# Web forward-hazard badge only: proximity older than this reads "--" instead of a stale CLEAR.
# Display concern, NOT a motion gate -- the controller checks whatever sample it is handed.
WEB_HAZARD_STALE_SEC = 1.5

# --- HEAD ANGLE NUMBERING (2026-10-31) ---
# Every pan/tilt angle in this file and the code is a requested angle in which 90/90 is the head's
# centre: pan straight ahead, tilt level. Each robot's servo trims (SERVO_PAN/TILT_OFFSET_DEG below)
# map that onto its servos. Before 2026-10-31 robot1's home was pan 93 / tilt 100; angles in older
# comments, engineering notes entries and calibration captures are in that numbering: pan 3 and tilt 10
# higher than today's (subtract 3 / 10 to convert). Values defined as "forward +- x" (pan 45/90/135
# sweeps) were already relative to 90 and did not change.
#
# --- manual camera jog (drivers/pan_tilt.py) ---
# Bounds sit strictly INSIDE the driver's effective range: drivers/servo.servoMove subtracts
# offsetPan/offsetTilt then clamps per-channel (drivers/servo.py _CLAMP_RANGE). 2026-08-06: pan
# servo replaced (offsetPan 15->45, clamp [-40,130], validated live against the new servo's rated
# hard stops); tilt servo unchanged but its mount was bumped during that rework and re-centered
# (offsetTilt 43->18, clamp floor 30->0 and ceiling 150->185, both driven to and confirmed
# hardware-safe) -- the usable REQUESTED range is now pan [5,175] and tilt [18,203]. Asking outside
# that is silently swallowed -- the same trap already recorded for ESCAPE_SECTOR_PAN_DEG.
CAM_JOG_STEP_DEG = 6.0
# With config.py's 0/0 servo trims a requested angle is the servo hat position, so these defaults are the driver
# clamp's validated end points (pan raw [-40, 130], tilt raw [0, 180]). A robot with trims sets its own bounds in
# config_local.py (requested = raw + trim). The notes below are in requested angles under the old 42/8 trims.
CAM_PAN_MIN_DEG = -40.0
CAM_PAN_MAX_DEG = 130.0
# Widened 50/160 -> 5/175 (2026-09-08, operator request: right-side pan stopped too soon). Same
# situation as CAM_TILT_MIN_DEG below: 5/175 is not new exploration, it is drivers/servo.py's own
# deeper _CLAMP_RANGE for pan ([-40,130] raw + offsetPan=45), already confirmed hardware-safe on
# 2026-08-06 ("both driven to and confirmed hardware-safe... 5 units inside each validated hard
# stop"). That deeper clamp already floors/ceilings requests outside [5,175] regardless of this
# constant, so this just lets the jogger reach the points already validated instead of refusing
# before the request gets there. Going past 5 or 175 is unexplored and needs its own incremental,
# watch-for-strain pass on _CLAMP_RANGE.
CAM_TILT_MIN_DEG = 0.0
# Lowered 78 -> 18 (2026-09-08, operator request after the OV9281 camera swap): the operator felt
# the head could physically tilt further upward than 78 allowed. 18 is not a new exploration -- it
# is drivers/servo.py's own deeper _CLAMP_RANGE floor (raw=0, requested=18 after offsetTilt),
# already confirmed hardware-safe back on 2026-08-06 ("moves freely, no strain, no mechanical stop
# reached even at 0"). That deeper clamp silently floors anything below 18 regardless of this
# constant, so this just lets the jogger reach the point already validated instead of refusing
# before the request gets there. Going PAST 18 (raw<0) is genuinely unexplored and needs its own
# incremental, watch-for-strain pass on _CLAMP_RANGE, same discipline as the original calibration.
# Raised 188 -> 198 (2026-08-06, operator request): the tilt re-centering after the pan rework
# (see drivers/servo.py) uncovered ~15-20deg of downward headroom this servo has always had but was
# never asked for under the old offset. Driven to and confirmed hardware-safe up to raw=190 (clean
# saturation at 200, no strain); 198 needs raw=180, 5 raw-units inside that validated point.
CAM_TILT_MAX_DEG = 180.0
# Home is the head's centre on every robot: pan straight ahead, tilt level. What robotmain commands at
# init and on idle.
CAM_HOME_PAN_DEG = 90.0
CAM_HOME_TILT_DEG = 90.0
# Before a distance drive or an arc, the wheels wait until this long after the last head move: the servo ramp
# finishing and the mount ringing out (~1.0 s), plus ~0.3 s for a still frame to land, so the camera and the 8x8
# (they share the head) look straight ahead, still, as the robot starts.
HEAD_SETTLE_BEFORE_DRIVE_SEC = 1.3
# Requested angle minus the servo hat's position for that angle (drivers/servo.py offsetPan /
# offsetTilt): each robot's trims put 90/90 at its head's centre. 0 here (requested angle = servo hat
# position); each robot sets its own head's trims in config_local.py.
# Raising one turns that servo the other way for every request (pan: right, tilt: up).
SERVO_PAN_OFFSET_DEG = 0
SERVO_TILT_OFFSET_DEG = 0

# Camera/8x8 tilt for LINE FOLLOW. Higher = aimed further DOWN.
#
# Set from hardware on 2026-08-03, replacing a hardcoded 160 in robotmain that made line follow
# unusable. The 8x8 ToF is co-mounted with the camera, so tilting far enough down to see the floor
# also aims the ToF at the robot's own chest -- and the overhead guard has no idea, because it
# assumes a fixed VL53L5CX_TILT_SENSOR_DEG and no caller passes it the live angle.
#
# Measured, same session, same spot. "nearest" is the minimum valid zone range in the frame;
# self-view = zones closer than 20 cm, which on this chassis can only be the robot itself.
#
#   (old numbering: subtract 10 for today's angles; 145 there is LINE_FOLLOW_TILT_DEG's 135)
#   servo tilt   nearest   self-view   verdict
#   100 (home)   68.2 cm       0       aimed forward; the floor is not usefully in frame
#   142          35.4 cm       0       clear
#   145 (this)   33.7 cm       0       clear -- floor from ~34 cm out
#   148          (not min-sampled)  0  clear
#   160 (was)     4.9 cm      21       CHEST. 21 >= SCAN_OVERHEAD_MIN_ZONES (3), so the overhead
#                                      guard fired every frame and the robot just backed up and
#                                      turned forever.
#
# 145 comes from two independent estimates that agree: fitting the observed floor plane to z=0 gave
# a sensor elevation of -55.25 deg (servo ~145.2), and interpolating the far-row range against the
# operator's hand-set "perfect" position gave ~146.
#
# ⚠️ Margin is thinner than it looks. At 145 the nearest floor return lands ~34 cm ahead against a
# SCAN_OVERHEAD_STOP_DISTANCE_CM of 30 -- about 4 cm of headroom before the FLOOR ITSELF starts
# reading as an obstacle. Do not raise this without re-checking the overhead guard, and do not
# assume it transfers to another surface or ride height.
LINE_FOLLOW_TILT_DEG = 135.0

# In-place spin stallguard: if a spin makes < SPIN_STALL_MIN_PROGRESS_IN of avg-wheel
# travel for SPIN_STALL_WINDOW_SEC continuously, treat it as a stall, cut drive (coast)
# and fault. Faster than the drive guard on purpose: the TB6612 has no current limiting,
# so a spin held against an obstacle at 100% PWM must be cut quickly to protect the chip.
# (Root cause of the 2026-07-12 driver death was a ~6s held spin stall.) - 2026-07-22
SPIN_STALL_WINDOW_SEC = 0.4
SPIN_STALL_MIN_PROGRESS_IN = 0.10

# In-place spin encoder-desync guard: an in-place spin turns both wheels by (nearly) equal
# amounts, so |left_progress| and |right_progress| should stay close. If they diverge by more
# than this, one channel is untrustworthy (e.g. a glitch/corrupt read) — fault instead of
# letting the corrupted average trip an early/late completion. Set well above real slip
# (calibration spins matched within <0.05in) but far below a gross corruption. - 2026-07-22
SPIN_ENCODER_DESYNC_MAX_IN = 5.0

# Straight-drive encoder-desync guard: the drive equivalent of SPIN_ENCODER_DESYNC_MAX_IN, added
# 2026-08-05 after a `robo test --move-box` drive leg terminated after ~4in of real travel on a
# commanded 24in. No fault path fired (detect_straight_drive_fault only catches one side fully
# STUCK while the other moves, not a spuriously large reading), so _handle_drive_distance's
# target check -- avg_abs_inches averaged over both wheels, same as spin -- silently accepted a
# corrupted/inflated sample as "target reached" and short-braked almost instantly. This is the
# same wrapped/glitched-encoder-read class SPIN_ENCODER_DESYNC_MAX_IN was built for in 2026-07-22;
# it just never got ported to drive. Reused spin's exact threshold rather than guessing a new one
# -- there is no real-drive L/R-imbalance calibration data yet, so treat this as a first-pass
# corruption backstop, not a tuned precision threshold. Re-derive from measured DRIVECONSIST data
# once a few clean runs exist.
DRIVE_ENCODER_DESYNC_MAX_IN = 5.0

# --- demand-relative stall detection (Documentation/BALANCE_PLAN.md Phase 1, 2026-09-16) --------------------
# Generalizes the absolute stall guards above (PRIMITIVE_DRIVE_STALL_*, SPIN_STALL_*) into
# one shared model (motion_dynamics.StallModel) that scales with the ACTUAL commanded ramp, so a
# gentler decel/launch profile cannot false-trip it -- today's absolute "< MIN_PROGRESS_IN in
# WINDOW_SEC" checks assume something close to the current trapezoid's shape, which is exactly
# what Documentation/BALANCE_PLAN.md's later phases (jerk-limited decel, per-surface profiles) are going to
# change. Wired into _handle_drive_distance/_handle_arc_distance/_handle_spin as an alternate path
# alongside the existing absolute checks, selected by the flag below -- the absolute checks are
# UNCHANGED and still the default. Default OFF per Documentation/BALANCE_PLAN.md invariant 5 (every new
# behaviour ships off, enabled one phase at a time with logs watched); turn on for a controlled
# `robo drive`/`robo scan` comparison session per the plan's Phase 1 validation order, not as a
# blanket default flip.
STALL_DEMAND_RELATIVE_ENABLE = True      # hardware-validated 2026-09-17 on carpet (worst case),
# after retuning STALL_ARM_MIN_IN -- see that constant's own comment for the false-stall it fixed
# Fault once measured/expected progress falls below this ratio (armed only past STALL_ARM_MIN_IN
# of expected progress -- see motion_dynamics.StallModel). 0.5 is a first-pass, deliberately
# conservative starting point per Documentation/BALANCE_PLAN.md's own instruction not to tune blind -- retune
# against recorded carpet/hardwood traces (Phase 1's own validation order) before trusting it live.
STALL_PROGRESS_RATIO = 0.35
# 2026-09-30: 0.5 -> 0.35. Live explore on carpet logged 77 spin stalls in one day, almost all at
# ratio 0.31-0.50 -- the steady-state carpet ratio sits right ON 0.5, so the detector was tripping on
# ordinary friction (and on short spins where expected_inches outran the whole target during the
# decel leg), not on real seizures. A genuine stall (ratio near 0) is still caught, and the spin
# timeout remains the backstop.
# Raised 0.3 -> 1.0 on 2026-09-17 hardware testing: reusing MOTION_LAUNCH_BREAKFREE_IN's value
# (0.3) put the arming point RIGHT at the edge of the launch/breakfree window, so the check started
# judging while the spin was still creeping up to speed and SpinRampAssist hadn't engaged yet
# (assist_boost=0.00 in every fault below). Confirmed on hardware: CCW 180 faulted 3/3 attempts at
# ratio 0.46-0.48 (CCW's documented ~3x-worse carpet traction vs CW made it consistently land on
# the wrong side of STALL_PROGRESS_RATIO=0.5 during breakfree), and a CW 90 faulted once too, at
# ratio 0.498 -- same mechanism, just intermittent rather than consistent because CW's traction is
# better. All faults: `navigation spin stall(demand-relative) ... expected_inches=0.3-0.45
# ratio=0.46-0.50 launching=True`. 1.0in is comfortably past where every observed false stall
# fired, giving the launch ramp and the closed-loop assist time to actually engage before the
# check starts judging.
STALL_ARM_MIN_IN = 1.5  # 1.0 -> 1.5 2026-09-30: let the ramp/assist engage further before judging
# 2026-09-30: a low cumulative ratio only faults if the chassis ALSO gained less than
# STALL_RECENT_MIN_IN over the trailing STALL_RECENT_WINDOW_SEC. Retuning the ratio alone never
# worked: on carpet the tracks run at ~1/3 of the model ideal speed, so measured/expected decays
# steadily and trips any threshold (30 stalls logged at ratio 0.345-0.35 right after 0.5 -> 0.35).
# 0.15in/0.6s = 0.25 in/s, the same floor as the old absolute SPIN_STALL guard; set the window to
# 0.0 to fall back to the ratio-only test.
STALL_RECENT_WINDOW_SEC = 0.6
STALL_RECENT_MIN_IN = 0.15

# --- spin ramp profile + closed-loop floor (2026-08-03) ---------------------------------------
# WHY: the MOTION_RAMP_* trapezoid is open-loop and commands a DUTY, not a speed.
# MOTION_RAMP_MIN_SPEED=0.6 turns the tracks at ~3.6 in/s on hardwood and at ~0 in/s on deep pile,
# so on carpet the decel leg cuts duty toward the floor on schedule while the chassis grinds to a
# halt. Measured on the floor 2026-08-03: 4 of 6 regression spins faulted; a -360 spin reached
# 21.859 of 21.877 in (99.9%) and could not finish the last 0.02 in; two of the four died inside
# the decel leg at 0.85 and 0.60 duty. Geometry makes it worse for short spins -- a 90deg spin is
# 5.17 in against 4.5 in of ramp_up+ramp_down, so only ~0.7 in (13%) ever reaches full PWM.
#
# THE SHAPE OF THE FIX: keep the trapezoid as a DEMAND and put a speed-closed floor under it
# (motion_ramp.SpinRampAssist). Below _MIN_IPS the floor rises, above _RELEASE_IPS it decays back.
# On hardwood the tracks never fall below _MIN_IPS, the boost stays 0.0, and the profile is
# identical to what it was -- so the anti-slip soft-start/soft-stop hardwood needs is preserved and
# SPIN_COAST_COMP_DEG does NOT need re-deriving. On carpet the floor lifts only as far as that
# surface demands. Same principle as MOTION_LAUNCH_* (which already does this at the START of a
# move), applied to the rest of the profile.
#
# SPIN-ONLY, deliberately. README section 9 asks for a spin-specific profile rather than changing
# both at once, and the 2026-08-03 A/B showed straight drives completing every time on the same
# surface where spins stalled -- a spin fights far more track friction than a straight line. It is
# also the smaller safety exposure: a spin does not translate, so raising duty to push through
# resistance cannot drive the chassis into whatever the resistance was.
#
# SPIN_RAMP_UP_IN / _DOWN_IN exist so the spin profile can be tuned WITHOUT touching straight
# drive, which shares MOTION_RAMP_*. They intentionally started at today's MOTION_RAMP_* values so
# the assist was the only change -- shortening the decel leg raises the speed at encoder cutoff,
# which changes coast and would force a SPIN_COAST_COMP_DEG recalibration on the real surface.
# Tune the assist first before EVER shortening _DOWN_IN.
#
# SPIN_RAMP_UP_IN raised 1.5 -> 3.0 in on 2026-08-05: operator observed track slippage on live spins
# with assist_peak=0.00 throughout (confirmed via SPINCONSIST), i.e. the open-loop ramp itself was
# the cause, not the closed-loop floor. Lengthening the ACCEL leg doesn't touch cutoff speed/coast,
# so unlike shortening _DOWN_IN this needs no SPIN_COAST_COMP_DEG recalibration. Side effect: for a
# 90 deg spin (~5.17 in target), UP+DOWN (3.0+3.0=6.0 in) now exceeds the target, so the profile
# degrades to a full triangle (motion_ramp.trapezoid_speed's overlap case) -- short spins no longer
# reach full commanded duty at all. That is the intended effect (lower peak torque -> less slip),
# but it changes SPINCONSIST overshoot on short spins and needs a fresh hardware A/B.
SPIN_RAMP_UP_IN = 3.0
SPIN_RAMP_DOWN_IN = 3.0
SPIN_RAMP_ASSIST_ENABLE = True
# Rate thresholds, in in/s of avg wheel travel. SPIN_ENCODER_EST_FULL_SPEED_IPS=6.0 is the nominal
# at full duty, so the trapezoid floor (0.6) nominally yields ~3.6 in/s on a surface it can move.
# _MIN_IPS=1.2 (20% of full) is therefore far below anything hardwood produces -- the assist must
# be a no-op there or it re-introduces the wheelspin the soft-start exists to prevent. The gap up
# to _RELEASE_IPS=2.0 is a deadband so the floor holds instead of chattering.
# ⚠️ Both are FIRST ESTIMATES from the nominal, not measurements. The instrument is the
# `assist_*` fields on the SPINCONSIST line -- see the validation note in AGENTS.md.
SPIN_RAMP_ASSIST_MIN_IPS = 1.2
SPIN_RAMP_ASSIST_RELEASE_IPS = 2.0
# Rise fast enough to rescue a spin before SPIN_STALL_WINDOW_SEC (0.4 s) faults it: the full
# 0.4 boost span is reached in ~0.27 s. Decay 3x slower so a surface that needed help keeps it
# through a transient rather than sawtoothing.
SPIN_RAMP_ASSIST_BOOST_PER_SEC = 1.5
SPIN_RAMP_ASSIST_DECAY_PER_SEC = 0.5
# Ceiling on the floor: 0.6 + 0.4 = 1.0. The assist ALSO never exceeds the commanded cruise speed,
# so a `robo spin 90 0.8` still tops out at 0.8 -- this primitive does not overrule its caller.
SPIN_RAMP_ASSIST_MAX_BOOST = 0.4
# Cumulative boosted seconds per move; past it the floor decays to zero and the existing stall
# guard / timeout wins. This bound is about MOTOR DRIVER LIFE, not stall detection -- a held stall
# at high duty is what killed the 2026-07-12 TB6612 (no current limiting; the motor's 1.5A stall
# current exceeded the chip's 1.2A continuous rating), and the stall guard reads encoder progress
# and is completely independent of this. A 360deg spin on carpet
# needs help mainly in the first 1.5 in and the last 3.0 in, so 2.5 s is generous for one move.
SPIN_RAMP_ASSIST_MAX_SEC = 2.5
# Rate is measured over a WINDOW, not per tick. The control loop runs at ~50 Hz and the encoder
# publishes at ~50 Hz with a worst gap of ~23 ms under motion, so adjacent ticks routinely see the
# same encoder sample -- a per-tick difference would read as a phantom stall. Keep this well above
# that gap.
SPIN_RAMP_ASSIST_WINDOW_SEC = 0.08
SPIN_RAMP_ASSIST_EMA_ALPHA = 0.5

# Closed-loop tread speed matching using encoder velocity.
DYNAMIC_SPEED_CONTROL_ENABLE = True
DYNAMIC_SPEED_CONTROL_ENGAGE_DELAY_SEC = 0.80
DYNAMIC_SPEED_CONTROL_MIN_DT_SEC = 0.08
DYNAMIC_SPEED_CONTROL_MAX_DT_SEC = 0.50
DYNAMIC_SPEED_CONTROL_MIN_COMMAND = 0.15
DYNAMIC_SPEED_CONTROL_FILTER_WINDOW = 3
DYNAMIC_SPEED_CONTROL_EMA_ALPHA = 0.35
DYNAMIC_SPEED_CONTROL_MAX_VALID_IPS = 12.0
DYNAMIC_SPEED_CONTROL_REVERSE_TOLERANCE_IPS = 0.75
DYNAMIC_SPEED_CONTROL_TARGET_FULL_SPEED_IPS = 6.0
DYNAMIC_SPEED_CONTROL_PID_KP = 0.40
DYNAMIC_SPEED_CONTROL_PID_KI = 0.08
DYNAMIC_SPEED_CONTROL_PID_KD = 0.00
DYNAMIC_SPEED_CONTROL_PID_INTEGRAL_LIMIT = 0.60
DYNAMIC_SPEED_CONTROL_MAX_TRIM = 0.20
DYNAMIC_SPEED_CONTROL_LOG_EVERY_SEC = 0.5

# --- motor driver (MAX14870) on the custom motor PCB (hardware/custom-hat-pcb.md) -----------------
# DIR+PWM interface, one Pololu MAX14870 carrier per side, on every robot (Pi 4 and Pi 5).
#
# PWM: hardware PWM0 on GPIO18/19 (physical pins 12/35), with `dtoverlay=pwm-2chan,...` and the
# `gpio=18,19=op,dl` cold-boot backstop in /boot/firmware/config.txt. The left carrier's PWM is on
# GPIO19, the right's on GPIO18. Channel numbers are the Pi 4's (BCM2711 PWM0 channels 0/1); the
# Pi 5's RP1 numbers the same pins 2/3, set in its config_local.py.
MOTOR_MAX14870_HARDWARE_PWM = True
MOTOR_LEFT_PWM_CHANNEL = 1   # GPIO19, physical pin 35 -- hardware-PWM channel index
MOTOR_RIGHT_PWM_CHANNEL = 0  # GPIO18, physical pin 12 -- hardware-PWM channel index
# Software-PWM fallback (MOTOR_MAX14870_HARDWARE_PWM = False): gpiozero on the same pins.
MOTOR_LEFT_PWM_GPIO = 19     # physical pin 35
MOTOR_RIGHT_PWM_GPIO = 18    # physical pin 12
MOTOR_LEFT_DIR_GPIO = 6      # physical pin 31
MOTOR_RIGHT_DIR_GPIO = 5     # physical pin 29
# Flip one side's DIR level when that motor's two wires are swapped at its connector, so a positive
# (forward) command still drives the wheel forward. Set per robot in config_local.py.
MOTOR_LEFT_DIR_INVERT = False
MOTOR_RIGHT_DIR_INVERT = False
# Inaudible and well within the MAX14870's 0-250kHz range. Only used when
# MOTOR_MAX14870_HARDWARE_PWM=True.
MOTOR_PWM_FREQUENCY_HZ = 20000
# Software-PWM fallback frequency (gpiozero PWMOutputDevice, bit-banged): 20kHz is not achievable
# reliably in software, so this is for bring-up only.
MOTOR_PWM_FREQUENCY_SW_HZ = 100
# EN (active-low): GPIO4 left, GPIO8 right (physical pins 7/24). The PCB's 10k pull-ups hold both
# drivers OFF until software drives EN low, and stop(brake=False) coasts by raising EN (tri-state).
# GPIO8 is also SPI0 CE0: keep `dtoverlay=spi0-1cs` out of config.txt.
MOTOR_LEFT_EN_GPIO = 4
MOTOR_RIGHT_EN_GPIO = 8
# ~FAULT (active-low, open-drain, pulled up to the Pi's 3V3 on the PCB): the MAX14870 pulls it low on
# over-current or over-temperature and shuts its own outputs off. GPIO25 left, GPIO26 right.
# Read-only: a trip is logged, the chip itself does the protecting.
MOTOR_LEFT_FAULT_GPIO = 25
MOTOR_RIGHT_FAULT_GPIO = 26

# Switched outputs on the custom motor PCB (hardware/custom-hat-pcb.md, drivers/power_outputs.py):
# low-side N-FETs, active-high, 100k gate pull-downs so they are off at boot and whenever robotmain
# isn't running. Name -> BCM GPIO, named after what is plugged in: FAN1/FAN2 (J4/J5) drive the
# camera-head IR LEDs, AUX5V (J9) the laser diode, AUX3V3 (J10) is spare. Every output starts OFF.
# `robo output <name> <on|off>` switches any of them; `robo laser <on|off>` switches the one named
# "laser".
POWER_OUTPUT_GPIOS = {"ir1": 24, "ir2": 17, "laser": 12, "aux3v3": 13}
# Software PWM rate on those pins (the IR LEDs run at a duty below 100%). 2 kHz puts many cycles in
# every exposure, so a frame never catches the LEDs mid-cycle as a dark band and the timing jitter of
# software PWM averages out instead of flickering the image brightness.
POWER_OUTPUT_PWM_HZ = 2000

# IR LEDs at the camera head (drivers/ir_lights.py): POWER_OUTPUT_GPIOS names that drive them, empty =
# none. They come on at IR_LED_DUTY once the camera's mean gray level (0-255) has stayed below
# IR_LED_DARK_LEVEL for IR_LED_HOLD_SEC. While on, every IR_LED_RECHECK_SEC they go off and the
# first frame IR_LED_SETTLE_SEC later is read: at or above IR_LED_LIGHT_LEVEL they stay off.
IR_LED_OUTPUTS = ("ir1", "ir2")
IR_LED_DUTY = 0.5
IR_LED_DARK_LEVEL = 25.0
IR_LED_LIGHT_LEVEL = 45.0
IR_LED_HOLD_SEC = 2.0
IR_LED_RECHECK_SEC = 30.0
IR_LED_SETTLE_SEC = 0.3
IR_LED_PROBE_TIMEOUT_SEC = 2.0

# Per-side motor trim. Multiplies commanded PWM duty cycle per side
# (drivers/max14870_motor.py::_write_side); duty is clamped to [0,1] AFTER this multiply, so a
# scale > 1.0 is silently a no-op whenever the commanded speed is already above ~1/scale (i.e.
# most max-speed drives/spins) -- always trim the FASTER side down, never the slower side up.
# Straight-line drive veered ~2in right over a 4ft (48in) run (2026-09-23, operator report). A
# small-angle estimate (theta ~= 2*drift/dist; dv/v_avg ~= theta*track_width/dist) predicted ~1%,
# but the real fix needed was much larger -- hardware-validated 2026-09-23 by bisecting on the
# actual robot: 1.00 (no effect expected -- wrong), 0.90 (overcorrected, veered left, confirming
# the knob works), 0.95 (near-perfectly straight over the same 4ft run). Left trimmed down rather
# than right trimmed up because right > 1.0 is a no-op whenever commanded speed is already near
# max (see clamp note above). Later 0.95 -> 0.97 (2026-09-30).
# 2026-10-17 (operator, hardwood, recorded legs toward tag 7): with left 0.97 the
# robot veered LEFT ~16 deg over 66 in at speed 0.6, and gyro (15.7) and encoders (16.8) agreed, so it
# was per-side speed, not slip. Left -> 1.00 gave 8.0 deg/50 in; right 0.99 -> 7.9 deg/60 in; right
# 0.98 -> 6.5 deg/60 in; right 0.97 -> +3.5 deg/60 in at 0.6, +0.8 at 0.8, +2.2 at 1.0, +3.3 at 0.4.
MOTOR_LEFT_SCALE = 1.000
MOTOR_RIGHT_SCALE = 0.970
# Battery-voltage duty compensation (2026-09-30). PWM duty is a fraction of the PACK voltage, so a
# sagging battery delivers proportionally less torque at the same duty -- on carpet that is the
# difference between a spin breaking free and a real stall (11.7V logged repeated seizures at
# ~60-65% spin duty with the ramp assist already maxed). Every commanded duty is multiplied by
# MOTOR_VOLTAGE_COMP_REF_V / filtered_battery_V, clamped to [1.0, MOTOR_VOLTAGE_COMP_MAX_GAIN]: no
# change at or above REF_V (the plateau voltage the spin/drive tuning was done at), and at most a
# 15% boost (reached at ~10.9V) below it. Uses the 10 s moving-average voltage, so a short load sag
# barely feeds back into the gain. Set ENABLE False to restore raw duty.
MOTOR_VOLTAGE_COMP_ENABLE = True
MOTOR_VOLTAGE_COMP_REF_V = 12.5
MOTOR_VOLTAGE_COMP_MAX_GAIN = 1.15
# Motor over-voltage limit (2026-10-14, operator requirement). The motors are rated 12V max but the
# pack can sit at up to 14.0V (operator, corrected from 16.8V 2026-10-14), and PWM duty x pack V
# is what the motor actually averages.
# So the FINAL duty magnitude is capped at MOTOR_MAX_V / pack_V (1.0 at or below MOTOR_MAX_V,
# ~0.857 at 14.0V). Always on, applied after the low-battery compensation above in the controller's
# single output funnel (_write_drive_state), so the two never fight: compensation only boosts
# below MOTOR_VOLTAGE_COMP_REF_V, this only ever lowers, and it wins wherever both apply. When
# a side exceeds the cap both sides scale together, so arcs/trims keep their left:right ratio.
# Voltage used is max(raw, filtered): the raw reading catches a charger plug-in within one
# battery reading instead of the average's ~5 s lag, and under load sag the filtered value
# keeps the cap conservative. No valid reading -> MOTOR_VOLTAGE_LIMIT_UNKNOWN_V (fail safe: assume
# the worst-case pack). Tools that drive the raw motor driver directly (tools/*.py) bypass this.
MOTOR_VOLTAGE_LIMIT_ENABLE = True
MOTOR_MAX_V = 12.0
MOTOR_VOLTAGE_LIMIT_UNKNOWN_V = 14.0

# SLAM — sensor geometry (Phase 1)
# All offsets in cm; robot frame +X = forward, +Y = left.
# FORWARD/LATERAL/HEIGHT are the 8x8's position with the head at pan straight-ahead
# (VL53L5CX_PAN_ZERO_DEG) and tilt VL53L5CX_TILT_DEG; mapping/sweep.py::sensor_pose_robot() moves it
# from there with the pan/tilt levers below.
# Re-measured 2026-09-24: spin centre = midpoint of the tread ground contact, 5.5in behind the tread
# fronts; lens 5.0in (12.70cm) ahead of it, ToF 1.27cm behind the lens -> 11.43 (was 10.80). Cross-check:
# wall sweep puts the wall at 83.5cm with this vs 83.8cm tape.
VL53L5CX_FORWARD_OFFSET_CM = 11.43
VL53L5CX_LATERAL_OFFSET_CM = 0.0
# 38.74 (15.25in) was stale: tape-measured 13in (33.0cm) at home tilt 2026-09-24, and the ToF's own
# floor-plane fit (tools/tof_cam_edge_cal.py analyze-floor, steep poses) agrees at ~34-35cm.
VL53L5CX_HEIGHT_CM = 33.0
VL53L5CX_TILT_DEG = 90.0

# 8x8 pan/tilt head kinematics, measured 2026-09-24 with tools/tof_cam_edge_cal.py, ToF only (no
# camera): robot squared to a flat wall, pan and tilt sweeps, one plane fit per pose
# (maps/tofcal_wall). Replaces the old assumptions: pan 90 = straight ahead, 1 servo deg = 1 real
# deg, sensor rotating about its own centre, range measured along the ray.
#   pan : head yaw = MAP_PAN_SIGN * GAIN * (pan - ZERO). Fit residual 0.7 deg rms -- that is servo
#         repeatability per commanded position, not model error. ZERO is relative to the robot
#         squared by tape to the wall (27.5in both treads), so +-~1 deg.
#   tilt: elevation from a table, not a gain. Servo 64-108 against the wall is linear at
#         0.90 deg/deg; past ~108 the only data is the floor seen steeply (>= tilt 124, ~1.17 deg/deg),
#         and the floor seen at grazing angles is biased ~4 deg (a zone reports its nearest ~10%), so
#         108-124 is a straight bridge between the two. Every autonomous tilt is clamped <= 105
#         (AUTONOMOUS_TILT_MAX_DEG), inside the wall-calibrated span.
#   levers: sensor ~10.8cm ahead of / 0.5cm below the tilt axis; ~1.3cm ahead of the pan axis. Both
#         come from how the wall distance changes across a sweep and are only loosely determined
#         (the tilt lever trades off against the elevation scale: +-3cm).
#   numbering: the servo angles in this block are the old numbering; the constants below are
#         today's (pan 3 lower, tilt 10 lower; HEAD ANGLE NUMBERING).
#   zone model: every number here was analysed with zones evenly spaced in angle -- the model
#         mapping/sweep.py projects with. (The first 2026-09-24 pass used a flat-grid layout for
#         the tilt analysis: table 64->+32.4 / 108->-8.2 / 124->-26.3 / 140->-45.3, lever 7.7 / -0.6.
#         The post data favours the angle layout, 0.44 vs 0.48 deg rms, so re-derived the same day.)
#   range: the VL53L5CX reports forward DEPTH per zone, not distance along the zone's ray (wall
#         planes fit 0.48cm rms as depth vs 1.34cm and 1/3 of zones rejected as radial).
VL53L5CX_PAN_ZERO_DEG = 90.0
VL53L5CX_PAN_GAIN = 1.124
VL53L5CX_TILT_ELEVATION_TABLE = ((54.0, 31.7), (98.0, -8.0), (114.0, -27.1), (130.0, -45.8))
# Sensor elevation at VL53L5CX_TILT_DEG (-0.78), read straight off the table so the two can't
# disagree. Was a hand-set -10 ("10 deg down"), which predated the 2026-08-06 tilt re-centre.
VL53L5CX_TILT_SENSOR_DEG = next(
    e0 + (e1 - e0) * (VL53L5CX_TILT_DEG - t0) / (t1 - t0)
    for (t0, e0), (t1, e1) in zip(VL53L5CX_TILT_ELEVATION_TABLE, VL53L5CX_TILT_ELEVATION_TABLE[1:])
    if t0 <= VL53L5CX_TILT_DEG <= t1
)
VL53L5CX_TILT_LEVER_CM = 10.8
VL53L5CX_TILT_LEVER_UP_CM = -0.5
VL53L5CX_PAN_LEVER_CM = 1.25
VL53L5CX_RANGE_IS_DEPTH = True

# --- camera model (vision/pipeline.py, vision/robotcamera.py) ---
# Which physical camera is installed on THIS robot. Both run monochrome, YUV420. The model also picks
# the default CAMERA_CAPTURE_SIZE (each entry's "capture_size" below: 640x480 for the OV5647, 640x400 for
# the OV9281; a Pi 5 runs the OV9281 at its native 1280x800 via CAMERA_CAPTURE_SIZE_OVERRIDE). It exists so the
# code/journal know which sensor is expected and a real mismatch is caught
# at startup (roboCamInit's model check), not silently assumed.
# ⚠️ CAMERA_INTRINSICS_BY_MODEL below is calibrated only at each entry's capture_size (and, for an entry with a
# "native_size", that sensor mode, see below) -- any other CAMERA_CAPTURE_SIZE warns at import and runs on
# unverified intrinsics with no undistort (never assume a naive linear scale).
CAMERA_MODEL_OV5647 = "ov5647"
CAMERA_MODEL_OV9281 = "ov9281"
CAMERA_MODEL = CAMERA_MODEL_OV5647
# Camera mounted upside down: rotate every frame 180 deg right after lens undistortion
# (vision/undistort.py::undistort_image), so detectors and geometry see an upright image. Set per robot
# in config_local.py; robot2's camera is upright. CAMERA_CX/CY below then describe the
# rotated image; the undistort remap itself still runs in sensor orientation (CAMERA_SENSOR_CX/CY).
CAMERA_ROTATE_180 = False

# CAMERA_FX/FY/CX/CY/HFOV_DEG/VFOV_DEG are resolved FROM CAMERA_MODEL, at the bottom of this file
# (after the config_local override below, so a robot only has to set CAMERA_MODEL there -- not
# duplicate calibration numbers per robot). Add a new key here for a third camera rather than
# overriding the resolved constants directly. See mapping/tag_map.py::camera_params() (the
# consumer) and tools/camera_calibrate.py (how these were measured).
#
# LENS UNDISTORTION (2026-10-01): a model entry that carries a "lens" block gets every captured
# frame undistorted (vision/undistort.py, applied in vision/pipeline.py::capture_bundle) BEFORE any
# consumer sees it. The entry's top-level fx/fy/cx/cy/hfov_deg/vfov_deg then describe the
# UNDISTORTED image -- an ideal pinhole -- which is what every consumer (AprilTag pose, the 8x8
# overlay) must use; the "lens" block holds the RAW sensor calibration the remap is built
# from. An entry with no "lens" block (the OV5647) is passed through untouched, as before.
#   lens["size"]  (w, h) the calibration was taken at; any other CAMERA_CAPTURE_SIZE disables the
#                 undistort and warns (the maps are resolution-specific)
#   lens["fx".."cy"], lens["dist"]  cv2 model (k1, k2, p1, p2, k3) of the RAW image
#   "native_size"  the full sensor mode that capture_size is a 2x2 bin of (same field of view). Capturing at it
#                 scales the calibration exactly: f x2, c -> 2c + 0.5, distortion unchanged (it is normalized).
# To recalibrate (e.g. at a bigger resolution): tools/lens_calibrate.py capture|live, then
# `calibrate` -- it prints this whole entry (raw "lens" numbers plus the smallest-crop pinhole).
CAMERA_INTRINSICS_BY_MODEL = {
    CAMERA_MODEL_OV5647: {
        # fx/fy calibrated 2026-05-15: VL53 ground truth at 15in from Tag 1, 10 samples, stdev
        # 1.9px. HFOV: spec sheet 75.5 deg is diagonal; true HFOV = 48.8 deg.
        "capture_size": (640, 480),
        "fx": 706.0, "fy": 706.0, "cx": 320.0, "cy": 240.0,
        "hfov_deg": 48.8, "vfov_deg": 37.6,
    },
    CAMERA_MODEL_OV9281: {
        # 640x400 = the sensor's 1280x800 mode binned 1:1 (full field). RAW-image calibration of robot2's
        # lens: tools/lens_calibrate.py, 36 frames from a head sweep across a 9x6-inner-corner board at
        # 30 in, RMS reprojection 0.107 px, corners at every frame edge (maps/lens_2026-11-04_640x400 on
        # robot2). Pinhole: the smallest f with >= 10 px of raw margin; the remap samples raw x 48..608,
        # y 10..388.
        "capture_size": (640, 400),
        "native_size": (1280, 800),
        "fx": 575.8, "fy": 575.8, "cx": 346.53, "cy": 196.3,
        "hfov_deg": 58.0, "vfov_deg": 38.3,
        "lens": {
            "size": (640, 400),
            "fx": 574.6908, "fy": 573.9996, "cx": 346.5321, "cy": 196.3007,
            "dist": (-0.44509972745183274, 0.18816621550429108,
                     -0.0012240831863325103, -0.0004871796234971138, 0.0),
        },
    },
}
# This robot's own lens calibration, set in config_local.py: keys of a CAMERA_INTRINSICS_BY_MODEL entry ("fx",
# "fy", "cx", "cy", "hfov_deg", "vfov_deg", "lens") that replace the CAMERA_MODEL entry's. Two cameras of the
# same model differ in optical centre and distortion, so each robot calibrates its own (tools/lens_calibrate.py;
# hardware/head_calibration_procedure.md Step 1). None uses the table entry.
CAMERA_INTRINSICS_LOCAL: dict | None = None

# Pixel-unit tunables (APRILTAG_*_DIAMETER_PX, the face tiles, face/tag steering windows)
# were tuned at each model's 640x480 image. Code scales them by CAMERA_PX_SCALE = CAMERA_FX / this
# model's reference fx (resolved at the bottom of this file) so they keep their angular / range meaning
# at any calibrated size: 1.0 at 640x480, 0.835 for the OV9281 at 640x400.
CAMERA_PX_REF_FX_BY_MODEL = {
    CAMERA_MODEL_OV5647: 706.0,
    CAMERA_MODEL_OV9281: 680.0,
}

# Camera geometry (co-mounted with VL53L5CX on pan/tilt). FORWARD/HEIGHT re-measured on the current
# OV9281 mount 2026-09-24, head at home. Nothing reads CAMERA_FORWARD_OFFSET_CM yet -- AprilTag
# localization treats the lens as if it sat at the spin centre (12.7cm error along the heading).
CAMERA_FORWARD_OFFSET_CM = 12.70    # lens ahead of the spin centre (5.0in, measured 2026-09-24; was 10.80)
CAMERA_LENS_AHEAD_OF_VL53_MM = 12.7 # lens protrudes this far ahead of the VL53 sensor face
CAMERA_LATERAL_OFFSET_CM = 0.0
CAMERA_HEIGHT_CM = 35.0             # ToF 33.0 (13in tape) + lens centre 1.97cm above the 8x8 centre (calipers)
# CAMERA_HFOV_DEG/CAMERA_VFOV_DEG themselves are resolved from CAMERA_INTRINSICS_BY_MODEL at the
# bottom of this file.

# VL53L5CX zone geometry
# ZONE_FOV_DEG: NOMINAL angular width of one zone (~45° total FoV / 8 zones). Superseded by the measured
# VL53L5CX_ZONE_FOV_H_DEG / _V_DEG below for all projection; kept for callers that only need a rough size.
# ZONE_COL_SIGN: flip to -1 if the point cloud appears left-right mirrored during validation.
VL53L5CX_ZONE_FOV_DEG = 5.625
# Measured 2026-09-24 (tools/tof_cam_edge_cal.py): 5.847/5.854 H from post sweeps at 24in/48in,
# 6.07 V from a tilt sweep over a horizontal edge -- the FoV is not quite square. Zones are evenly
# spaced in angle (a flat-grid tan layout fits the wall data no better: 0.477 vs 0.471 cm).
# Re-measured against the calibrated camera (hardware/head_calibration_procedure.md Step 6), 2026-12-09: post
# sweeps at 29.5 in and 52 in gave 6.112 / 6.165 deg per zone. The columns are not evenly spaced (gaps alternate
# ~5 and ~7 deg), so an even grid misses single columns by up to ~1.2 deg.
VL53L5CX_ZONE_FOV_H_DEG = 6.14
VL53L5CX_ZONE_FOV_V_DEG = 6.07
VL53L5CX_ZONE_COL_SIGN = -1  # confirmed on hardware 2026-05-14: col 0 is physically RIGHT (mirrored from ST datasheet)

# 8x8 ToF -> camera image alignment, used ONLY by the camera overlay (mapping/camera_overlay.py).
# Measured 2026-09-24 with tools/tof_cam_edge_cal.py: pan sweep across a taped vertical post at
# 24in and 48in (maps/tofcal_24in, maps/tofcal_48in). Both sensors ride the same head and are sampled
# at the same pose, so pan-servo gain/lever-arm errors cancel out of these numbers.
#   yaw   +3.48 / +3.17 deg   (ToF boresight is RIGHT of the camera optical axis; ~constant with range)
#   pitch  5.847 / 5.854 deg  per zone -> VL53L5CX_ZONE_FOV_H_DEG
#   roll  +1.7 / +0.7 deg     (small and not repeatable between runs -> left at 0)
# Vertical: tilt sweep over a horizontal edge (toy-box lid, wall 50cm behind; maps/tofcal_tilt_box).
# Single edge, so the ToF's partial-coverage threshold does not cancel as it does on the two-edged
# post; corrected with the post runs' own measured threshold (a zone reads near at ~10% covered:
# 0.11 at 24in, 0.09 at 48in) -> +-0.6 deg uncertainty from that alone.
#   pitch -1.68 deg (ToF aims BELOW the camera), vertical zone pitch 6.07 deg (FoV not quite square),
#   roll term +0.01 deg/col (confirms roll ~0), residual 0.56 deg over 56 zones.
# ⚠️ The numbers above were fitted on DISTORTED frames against an ASSUMED optical axis at the image
# centre (320, 240). The real principal point is (360, 229) -- 40px right, 11px above -- so the old
# "yaw +3.3 / pitch -1.7" were mostly that offset, not a ToF mounting error (atan(40/653) = 3.5 deg).
# Re-fitted 2026-10-01 by re-running `tof_cam_edge_cal.py analyze` / `analyze-tilt` on the SAME saved
# captures after undistorting every frame (maps/tofcal_{24in,48in,tilt_box}_undist on robot1), with
# the undistorted camera matrix in CAMERA_INTRINSICS_BY_MODEL:
#   yaw   -0.06 / -0.10 deg   (24in / 48in) -> the ToF boresight IS the camera optical axis
#   pitch -2.40 deg           (f=0.10 partial-coverage corrected; range -3.0 .. -1.8) ToF aims below
#   zone pitch H 6.04 / 5.92 (vs 5.85 kept: coupled to the pan-gain/wall fit, and the two ranges now
#                              disagree by 2%), V 6.03 (vs 6.07 kept)
# Frames are undistorted at capture now, so the overlay's pinhole projection is exact. Yaw also feeds
# mapping/head_geometry.camera_yaw_deg (tag bearing -> robot heading) -- it MUST be the offset of the
# optical axis the AprilTag pose is measured about, which is what the undistorted cx now defines.
# Re-measured against the calibrated camera (hardware/head_calibration_procedure.md Step 6), 2026-12-09: post
# sweeps at 29.5 in and 52 in gave -2.42 / -2.60 deg: the 8x8's zones look 2.5 deg to the camera's left although
# its board is parallel to the camera's.
VL53L5CX_CAM_YAW_DEG = -2.5         # + = ToF boresight toward image right
VL53L5CX_CAM_PITCH_DEG = -2.4       # + = ToF boresight toward image top
# Pan servo value that points the CAMERA (not the 8x8) straight ahead: the 8x8's straight-ahead pan
# shifted by the camera's yaw offset through the pan gain (~91.09).
# Start pose for the camera-tracking modes (AprilTag follow, face follow). On robot1 CAM_HOME_PAN_DEG
# (90) is ~1.1 deg right of this; a robot whose home is its calibrated straight ahead sets
# VL53L5CX_PAN_ZERO_DEG and this to match in config_local.py (both are derived before it is read).
# A CAMERA_PAN_YAW_TABLE (below) replaces both: this is then derived from the table.
CAM_STRAIGHT_PAN_DEG = VL53L5CX_PAN_ZERO_DEG - MAP_PAN_SIGN * VL53L5CX_CAM_YAW_DEG / VL53L5CX_PAN_GAIN
# This robot's measured camera yaw against the pan servo, set in config_local.py: ((pan servo command, camera yaw
# in degrees CCW from robot +X), ...), from camera sweeps across checkerboards on a wall the robot is squared to
# (hardware/head_calibration_procedure.md Step 4). A pan servo's 1-degree steps can move the head anywhere from
# 0.1 to 2 degrees, unevenly but repeatably, which one gain can't follow. When set, mapping/head_geometry
# interpolates it for the camera's direction and inverts it for a servo command, the 8x8 points
# VL53L5CX_CAM_YAW_DEG from the camera, and CAM_STRAIGHT_PAN_DEG is where the camera yaw crosses 0 (resolved
# after config_local.py, below). None uses VL53L5CX_PAN_ZERO_DEG and VL53L5CX_PAN_GAIN.
CAMERA_PAN_YAW_TABLE: Optional[tuple[tuple[float, float], ...]] = None
# This robot's measured camera elevation against the tilt servo, set in config_local.py: ((tilt servo command, camera
# elevation in degrees above level), ...), from camera sweeps across checkerboards on a plumb wall with the robot as
# it sits on a level floor, its own sit tilt included (hardware/head_calibration_procedure.md Step 5). When set,
# mapping/head_geometry.camera_elevation_deg reads it for everything that projects camera pixels (floor ranges for
# camera obstacles, person marks and the chase); past the table's ends it follows the shape of
# VL53L5CX_TILT_ELEVATION_TABLE. The 8x8's elevation is then the camera's plus VL53L5CX_CAM_PITCH_DEG (where its
# zones look against the camera, Step 6), and VL53L5CX_TILT_SENSOR_DEG is resolved from it after config_local.py.
# None: the 8x8's own VL53L5CX_TILT_ELEVATION_TABLE, and the camera's elevation is taken as the 8x8's.
CAMERA_TILT_ELEVATION_TABLE: Optional[tuple[tuple[float, float], ...]] = None

# Pan sweep parameters
SWEEP_PAN_START_DEG = 45.0
SWEEP_PAN_END_DEG = 135.0
SWEEP_PAN_STEP_DEG = 4.0
SWEEP_SAMPLES_PER_STEP = 3
SWEEP_SERVO_SETTLE_SEC = 0.20
SWEEP_SHORT_ARC_DEG = 60.0           # localization-mode arc (60°–120°)

# Hazard-triggered sweep (behaviors/map_space.py) -- deliberately narrower/coarser than the full
# mapping sweep above. Measured on hardware 2026-08-06: the full 90deg/4deg sweep (23 steps) took
# ~11-13s per hazard event, because each step waits for the 8x8's own ~5Hz background thread to hand
# back a frame captured AFTER the pan move (mapping/sweep.py::_fresh_hub_distance_array) -- that wait
# is gated by sensor cadence, not SWEEP_SERVO_SETTLE_SEC, so more steps costs ~0.2-0.5s each
# regardless of how fast settle is. 12s frozen at every hazard stop (this fired ~14 times in one
# 4-minute run) reads as the robot losing track / getting stuck, even though the odometry itself was
# fine. Narrowed to 7 steps (60/10 + 1) on 2026-08-06 to bring one sweep to ~3s.
#
# Narrowed again 2026-08-26, this time for a DIFFERENT reason: each sweep step is itself a
# servoMove() -- a real burst of I2C bus-lock acquisitions (see AGENTS.md's IMU section and
# drivers/servo.py's servoJump docstring) that measurably degrades IMU sampling under the shared
# fair bus lock, on top of the per-step time cost above. 10 -> 15deg cuts 7 steps to 5 (60/15 + 1),
# fewer servo moves and fewer 8x8-settle waits, same 60deg arc coverage. NOT re-validated for point
# yield on hardware -- re-check `robo map`'s marked-tag/point-cloud density if hazard sweeps start
# looking too sparse, per the same caution as the 2026-08-06 change: widen only if measurably too
# narrow to be useful, and don't "fix" slowness by lowering SWEEP_SERVO_SETTLE_SEC instead.
MAP_HAZARD_SWEEP_ARC_DEG = 60.0
MAP_HAZARD_SWEEP_STEP_DEG = 15.0
SWEEP_MAX_RANGE_CM = 150.0           # discard readings beyond this distance
SWEEP_MAX_HIT_HEIGHT_CM = 40.0      # reject hits above 40cm: above the robot, e.g. a ray that cleared a low object
# Reject downward-ray hits within this many deg of the floor plane: a grazing zone reports its
# nearest return (~4 deg short, 2026-09-24 head cal), which leaks past the 5cm cut as a phantom
# arc of obstacles.
SWEEP_FLOOR_GRAZE_TOL_DEG = 6.0
SWEEP_FREESPACE_CAP_BUFFER_CM = 5.0  # free-space cap: stop free votes this far before the nearest hit in sector
SWEEP_FREESPACE_CAP_SECTOR_DEG = 10.0 # angular width of each bearing sector for the cap lookup
# Floor hits (z < 5cm) vote free along their whole ray instead of being dropped (2026-10-14,
# operator choice). With the head level for a sweep, rows 0-2 land on the floor at ~85/120/200cm
# and the upper rows usually see nothing in range, so in an open room a sweep used to carve no
# free space at all. Trade-off the operator accepted: a downward ray passes OVER short things
# before it reaches the floor (row 0 is ~17cm up at 40cm out), so a low box inside ~80cm can be
# voted free -- the drive-time proximity sensors still catch it. Free votes stay capped by the
# nearest real hit in the sector (SWEEP_FREESPACE_CAP_*), same as obstacle rays. Only the live
# sweep (run_live_sweep) emits floor points.
SWEEP_FLOOR_RAYS_FREE = True


# SLAM — Phase 3: EKF pose estimator
# ACTIVE SPACE (2026-08-06): "hardwood" test space, 96in (243.84cm) x 99in (251.46cm), not a perfect
# square -- which dim is E-W vs N-S not yet confirmed on hardware. Tag 1 is assumed on the SOUTH
# wall (operator direction, consistent with the carpet space's convention below), not physically
# reverified in this room. Only ONE AprilTag is placed in this space (id=1, 12in/30.48cm high). Per
# the standing convention (Documentation/plan-archive/SLAM_PLAN.md
# "Decisions already made"), Tag 1 = map origin; robot faces +X when looking at it. See
# Documentation/plan-archive/SLAM_PLAN.md's Q8/Q9 for the full writeup, including why one tag is not a blocker for
# the current Phase 4 drive test (this dict isn't even read by the live scan/drive path -- only by the EKF debug
# tools, which are not wired into robotmain.py).
TAG_POSITIONS = {
    0: (0.0, 0.0, 0.0),   # only tag in the hardwood space -- origin, per convention (HOME_TAG_ID)
}
# Every printed tag is the same size: 100 mm outer black square, measured 2026-10-01 (the old 10.3
# default was ~3% too big, so every range from a tag pose came out ~3% too far). Tags without an
# entry in TAG_SIZES_CM use this; add a per-tag entry only for a tag that really is a different size.
TAG_DEFAULT_SIZE_CM = 10.0
TAG_SIZES_CM = {
    0: TAG_DEFAULT_SIZE_CM,
}

# Per-tag height above floor (cm). EKF observation model projects 3D measured
# range to horizontal range using these -- tags are NOT at a consistent height.
TAG_HEIGHT_CM = {
    0: 30.48,   # 12 in, hardwood space (2026-08-06)
}

# --- "carpet" test space (superseded 2026-08-06, kept for reference / easy restore) ---
# Training box: 53 in (134.62 cm) E-W, 58 in (147.32 cm) N-S. Tag 1 = map origin (south wall
# center). golden_box.json and the CCW-encoder-desync carpet measurements were taken here -- do
# not compare hardwood drift numbers against that map. To switch back, restore the three dicts
# above from these:
# TAG_POSITIONS = {
#     1: (0.0,    0.0,   0.0),    # south wall center — origin
#     2: (0.0,  147.32, 180.0),   # north wall center
#     3: (-67.31, 73.66, 90.0),   # west wall center
#     # tag 4 (east wall) not yet placed
# }
# TAG_SIZES_CM = {
#     1: 10.3,   # physically measured outer black square
#     2: 7.6,    # back-calculated from fx=707 calibration (physical measure was 78.5mm; detector tracks ~76mm)
#     3: 7.6,
#     4: 7.6,
# }
# TAG_HEIGHT_CM = {
#     1: 36.83,   # 14.5 in
#     2: 34.29,   # 13.5 in
#     3: 26.67,   # 10.5 in
#     # 4: TBD
# }

# CAMERA_FX/CAMERA_FY/CAMERA_CX/CAMERA_CY are resolved from CAMERA_INTRINSICS_BY_MODEL at the
# bottom of this file, keyed by CAMERA_MODEL.

# EKF process noise (tune on hardware)
# Pose belief (mapping/pose_belief.py, Documentation/LOCALIZATION_PLAN.md §1): one position and one heading sigma,
# grown by travel and shrunk by fixes. Rates from robot2's corrections at consecutive tag fixes on the 1st floor:
# 30-50 cm after 13-40 m of explore, heading 0.1-3.2 deg after 3000-9000 deg of turning (~0.05% of the angle turned).
POSE_SIGMA_GROWTH_CM_PER_CM = 0.02     # position sigma added per cm driven (includes heading-caused sideways error)
POSE_SIGMA_GROWTH_DEG_PER_DEG = 0.001  # heading sigma added per degree turned
POSE_SIGMA_MAX_CM = 500.0
POSE_SIGMA_MAX_DEG = 180.0
POSE_SIGMA_UNKNOWN_CM = 500.0          # after startup or a map load: the robot may have been carried
POSE_SIGMA_UNKNOWN_DEG = 180.0
POSE_FIX_TAG_SIGMA_CM = 5.0            # a squared-up tag fix (range ~2.5% / a few cm, heading solved from the tag)
POSE_FIX_TAG_SIGMA_DEG = 2.0
# Tag fixes replace the pose (as they always have) unless this is on; place and landmark fixes always blend.
POSE_FIX_BLEND_TAGS = False
# A blended fix farther than this many combined sigmas from the pose is refused, unless the caller says it is lost.
POSE_FIX_GATE_SIGMAS = 3.0
# Passive tag fixes (mapping/tag_passive_fix.py): while the robot sits still with the camera centred near a known
# tag -- manual driving, explore, any behaviour -- fix the pose from it; nothing turns or drives. With the tag within
# RELOC_FIX_APPROACH_CENTER_TOLERANCE_DEG of dead ahead it is the sighting the squared-up fix (behaviors/localize.py)
# trusts, so heading and position are fixed the same way (TAG_PASSIVE_FIX_SOLVE_HEADING). Off to the side, position
# only, and only while the pose's own heading is trusted. Idle vision scans for tags at TAG_PASSIVE_FIX_SCAN_HZ to
# feed it; other modes use whatever tags their behaviour already detects.
TAG_PASSIVE_FIX_ENABLE = os.environ.get("TAG_PASSIVE_FIX_ENABLE", "1").strip() not in ("0", "false", "False")
TAG_PASSIVE_FIX_SCAN_HZ = 2.0                # a scan costs ~110 ms at 1280x800 on the Pi 5
TAG_PASSIVE_FIX_SOLVE_HEADING = True         # tag near dead ahead: heading and position, as the squared-up fix
TAG_PASSIVE_FIX_MAX_HEADING_SIGMA_DEG = 5.0  # heading this sure or better: range x heading error stays a few cm
TAG_PASSIVE_FIX_SAMPLES = 3                  # consecutive frames of the tag that must agree (RELOC_FIX spreads)
TAG_PASSIVE_FIX_MAX_MOVE_CM = 2.0            # the pose may move this much across those frames: standing still
TAG_PASSIVE_FIX_REARM_CM = 20.0              # after a fix, the next waits for this much travel...
TAG_PASSIVE_FIX_REARM_DEG = 10.0             # ...or turn, or another tag: one stop is one measurement
EKF_ENCODER_NOISE_CM_PER_CM = 0.05   # position uncertainty per cm traveled
EKF_HEADING_NOISE_DEG = 1.0           # heading uncertainty per predict step
EKF_INIT_POS_SIGMA_CM = 5.0           # initial position uncertainty
EKF_INIT_HEADING_SIGMA_DEG = 5.0      # initial heading uncertainty

# EKF observation noise (tune on hardware)
EKF_TAG_RANGE_NOISE_CM = 3.0
EKF_TAG_BEARING_NOISE_DEG = 2.0

# Mahalanobis gate threshold (chi-squared, 2 DOF, 99% confidence = 9.21)
EKF_GATE_CHI2 = 9.21

# Video streaming
VIDEO_STREAM_ENABLE = True
VIDEO_STREAM_PORT = 8080
# Was a flat 2.0 (AGENTS.md: "the video stream is 2 fps -- ~free"), true only for the legacy
# in-process path where a behavior had to be running to push a frame at all. With PROC_VISION_PROCESS
# (stage 4), the vision process captures+encodes independently of any behavior, so this can go
# higher -- raised 2026-08-07. Real ceiling still depends on the ACTIVE vision mode: idle/line/
# apriltag are cheap (single-digit to tens of ms/frame -- see the `[TELEMETRY][sensors] vision ...`
# journal line, drivers/rate_stats.py), but face/security modes are bottlenecked by dlib face
# detection (measured ~643ms mean / 2262ms worst on this hardware, running "all detectors" mode)
# regardless of this setting. Env-overridable for tuning without a redeploy, same convention as
# VISION_PUBLISH_HZ.
VIDEO_STREAM_FPS = float(os.environ.get("VIDEO_STREAM_FPS") or 8.0)
# Operator-verified compact web video. Applied after annotations, only to the stream JPEG;
# capture, calibration and perception keep their full resolution. Preserve aspect ratio and
# never upscale smaller frames. Set max width to 0 for native-size streaming.
VIDEO_STREAM_MAX_WIDTH = int(os.environ.get("VIDEO_STREAM_MAX_WIDTH") or 640)
VIDEO_STREAM_JPEG_QUALITY = int(os.environ.get("VIDEO_STREAM_JPEG_QUALITY") or 75)

# Capture resolution/format, pulled out of vision/pipeline.py's old hardcoded
# CAMERA_MAIN_FORMAT/CAMERA_MAIN_SIZE module literals so a run can be switched without a code
# change. Env-overridable like VIDEO_STREAM_FPS above, same "one-line revert" requirement §4.3
# names -- default stays today's known-good 640x480 until §4.1's native-FOV check and §4.5's
# staged tests actually clear a higher setting. CAMERA_CAPTURE_SIZE is (width, height);
# CAMERA_CAPTURE_WIDTH/_HEIGHT env vars are read separately since a tuple doesn't have a clean
# single-env-var form.
# 2026-10-27: the default size now comes from CAMERA_MODEL (CAMERA_INTRINSICS_BY_MODEL's "capture_size",
# resolved at the bottom of this file); set BOTH env vars (or CAMERA_CAPTURE_SIZE_OVERRIDE in config_local)
# to force another (uncalibrated: it warns at import).
CAMERA_CAPTURE_SIZE_OVERRIDE: Optional[tuple[int, int]] = (
    (int(os.environ["CAMERA_CAPTURE_WIDTH"]), int(os.environ["CAMERA_CAPTURE_HEIGHT"]))
    if os.environ.get("CAMERA_CAPTURE_WIDTH") and os.environ.get("CAMERA_CAPTURE_HEIGHT")
    else None
)

# The vision child never puts a raw frame in this slot (only pre-encoded
# JPEG stream bytes + metadata, per vision/vision_proc.py's own header comment): 30-80 KB at 640x480,
# 130-260 KB at 1280x800 (median ~200 KB on robot2). vision/vision_proxy.py is the only
# creation site (ShmSlot(create=True, size=...)); attach-only calls name the slot and take its size from the
# segment (procs/shm_slot.py).
VISION_FRAME_SLOT_BYTES = 1048576
# Widest image the person and face detectors are given (see CAMERA_DETECTOR_FACTOR at the bottom of this file).
VISION_DETECTOR_MAX_WIDTH = 640

# SLAM — Phase 4: scan-to-map matching
SCAN_MATCH_SEARCH_RADIUS_CM = 25.0    # local search radius around EKF prior
SCAN_MATCH_MIN_CONFIDENCE   = 0.6     # discard match below this (map sparse or scan far off)
SCAN_MATCH_OCC_THRESHOLD    = 0.65    # log-odds probability above which a cell counts as occupied
LIKELIHOOD_FIELD_SIGMA_CM   = 5.0     # Gaussian sigma for obstacle distance scoring

# Heading search window for scan_to_map_match (widened 2026-08-06). Was a hardcoded +/-4deg (n_angle=2
# at 2deg steps) -- too tight even for ORDINARY driving: a Phase 4 hardwood drive test (out-and-back,
# no tags) measured 32.5deg of dead-reckoning heading drift over just a 120cm round trip, some of it
# real arc/veer the operator expects on every straight drive, not just unlucky slip. At +/-4 deg the
# matcher can only nudge POSITION to compensate for a heading error this size, which the plan already
# flagged as a false-confident-match risk. Widened per the plan's own "~+/-15deg" suggestion.
SCAN_MATCH_HEADING_SEARCH_DEG = 14.0   # total search is +/- this value
SCAN_MATCH_HEADING_STEP_DEG = 2.0      # unchanged resolution

# EKF observation noise for scan-match updates (scales with 1/confidence)
EKF_SCAN_POS_NOISE_CM       = 5.0
EKF_SCAN_HEADING_NOISE_DEG  = 5.0

# SLAM — Phase 5: visual place recognition
VISUAL_PLACE_ORB_FEATURES   = 1000   # max ORB keypoints per keyframe / query frame (native resolution)
VISUAL_PLACE_MATCH_THRESHOLD = 0.75  # Lowe ratio test threshold
# Place recognition (mapping/visual_place.py, Documentation/LOCALIZATION_PLAN.md §2; REQUIREMENTS LOC-3). On by
# default. Keyframes are taken in mapping behaviours, still, on a trusted pose; a relocalization that
# finds no tag queries them.
PLACE_RECOG_ENABLE = True
PLACE_DB_FILE = "places.npz"          # in MAP_DIR: saved, loaded and cleared with the map
PLACE_KEYFRAME_MAX_SIGMA_CM = 30.0    # pose belief must be this good to store a keyframe
PLACE_KEYFRAME_SPACING_CM = 75.0      # no new keyframe within this distance of one...
PLACE_KEYFRAME_SPACING_DEG = 30.0     # ...facing within this much of the same way
PLACE_KEYFRAME_STILL_SEC = 0.6        # chassis and head still this long before a keyframe frame is taken
PLACE_MIN_MATCHES = 25                # ratio-test matches for a keyframe to be a candidate
PLACE_VERIFY_CANDIDATES = 3           # best candidates checked geometrically
PLACE_MIN_INLIERS = 30                # essential-matrix inliers to accept a match
PLACE_MIN_INLIER_RATIO = 0.4          # ...and this share of the candidate's matches
PLACE_MAX_TILT_DEG = 8.0              # the rotation must be (nearly) a pure yaw: the robot is planar
PLACE_ROTATION_SV_RATIO = 1.15        # K^-1 H K singular-value spread still taken as a pure rotation
# A place fix puts the robot at the keyframe's position, give or take a sigma that grows with the keyframe's scene
# depth (the 8x8's median range over its upper six rows when the keyframe was taken; no return = PLACE_DEPTH_FAR_CM):
# a far scene barely changes as the robot moves along it (robot2, 1st floor: two hallway keyframes 1.1 m apart both
# verified from one spot). Unknown depth (keyframes from before it was recorded) takes the largest sigma.
PLACE_FIX_SIGMA_CM = 30.0             # least position sigma (a near scene)
PLACE_FIX_SIGMA_PER_DEPTH = 0.3       # position sigma per cm of scene depth
PLACE_FIX_SIGMA_MAX_CM = 150.0
PLACE_DEPTH_FAR_CM = 400.0            # an 8x8 zone with no return counts as this far
PLACE_FIX_SIGMA_DEG = 5.0
# Offset from the matched keyframe (mapping/visual_place.py::keyframe_offset_cm): a match verifies from more than a
# metre off the keyframe's spot, so the fix is moved by the offset the essential matrix gives (its direction) scaled by
# the keyframe's 8x8 scene depth. Without one (long view with no 8x8 return, too few triangulated points, implausible)
# the fix stays at the keyframe's spot with PLACE_KEYFRAME_SPACING_CM added to its sigma.
PLACE_OFFSET_ENABLE = False         # on once the spot checks off the keyframes pass (plan §5)
PLACE_OFFSET_MIN_POINTS = 20         # triangulated inliers in front of both cameras
PLACE_OFFSET_MAX_CM = 200.0          # a larger offset is not trusted
PLACE_OFFSET_SIGMA_CM = 15.0         # least sigma of an offset fix
PLACE_OFFSET_SIGMA_FRAC = 0.3        # ...plus this share of the offset (the scale is the 8x8's median, not the points')
PLACE_QUERY_TIMEOUT_SEC = 3.0
PLACE_CHECK_LOG = "maps/place_check.jsonl"  # `robo relocalize --place-check` results, outside MAP_DIR
PLACE_CHECK_SPIN_STEP_DEG = 35.0      # --place-check tag search: spin step, under the camera's ~49 deg width
CAMERA_TO_VL53_OFFSET_CM    = 0.0   # treat as co-located (separation < 3cm per Q3)

# --- per-robot local overrides (optional) ---
# local/config_local.py (the robot's private, gitignored local/ folder, beside local/robosense.toml and
# local/robot.env) overrides any name defined above -- e.g. a robot-specific CAMERA_MODEL. A dev box may have
# none. Every robot must run correctly on this file's defaults alone. Template:
# robot-configs/config_local.py.example. Must stay LAST in this file: anything defined below this point can't
# be overridden -- except what is resolved from config_local.py's values just below: CAM_STRAIGHT_PAN_DEG from
# a CAMERA_PAN_YAW_TABLE, and the camera intrinsics, so that a config_local.py CAMERA_MODEL override (e.g.
# robot2's "ov9281") takes effect on them too.
_LOCAL_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "local", "config_local.py")
if os.path.exists(_LOCAL_CONFIG):
    with open(_LOCAL_CONFIG, encoding="utf-8") as _local_config_file:
        exec(compile(_local_config_file.read(), _LOCAL_CONFIG, "exec"))  # noqa: S102
elif os.path.exists(os.path.join(os.path.dirname(os.path.abspath(__file__)), "config_local.py")):
    import sys as _sys

    print("config: config_local.py at the repo root is no longer read; move it to local/config_local.py",
          file=_sys.stderr)

if CAMERA_PAN_YAW_TABLE:
    CAMERA_PAN_YAW_TABLE = tuple(sorted((float(p), float(y)) for p, y in CAMERA_PAN_YAW_TABLE))
    if len(CAMERA_PAN_YAW_TABLE) < 2 or any(
        p1 <= p0 or y1 <= y0
        for (p0, y0), (p1, y1) in zip(CAMERA_PAN_YAW_TABLE, CAMERA_PAN_YAW_TABLE[1:])
    ):
        raise ValueError("CAMERA_PAN_YAW_TABLE needs >= 2 (pan, yaw) points with yaw rising strictly with pan")
    if not CAMERA_PAN_YAW_TABLE[0][1] <= 0.0 <= CAMERA_PAN_YAW_TABLE[-1][1]:
        raise ValueError("CAMERA_PAN_YAW_TABLE must span camera yaw 0 (straight ahead)")
    # Straight ahead: where the measured camera yaw crosses 0.
    CAM_STRAIGHT_PAN_DEG = next(
        p0 + (p1 - p0) * (0.0 - y0) / (y1 - y0)
        for (p0, y0), (p1, y1) in zip(CAMERA_PAN_YAW_TABLE, CAMERA_PAN_YAW_TABLE[1:])
        if y0 <= 0.0 <= y1
    )
if CAMERA_TILT_ELEVATION_TABLE:
    CAMERA_TILT_ELEVATION_TABLE = tuple(sorted((float(t), float(e)) for t, e in CAMERA_TILT_ELEVATION_TABLE))
    if len(CAMERA_TILT_ELEVATION_TABLE) < 2 or any(
        t1 <= t0 or e1 >= e0
        for (t0, e0), (t1, e1) in zip(CAMERA_TILT_ELEVATION_TABLE, CAMERA_TILT_ELEVATION_TABLE[1:])
    ):
        raise ValueError("CAMERA_TILT_ELEVATION_TABLE needs >= 2 (tilt, elevation) points with elevation falling "
                         "strictly as tilt rises")

    def _tof_table_at(t: float) -> float:
        pts = VL53L5CX_TILT_ELEVATION_TABLE
        if t <= pts[0][0]:
            (t0, e0), (t1, e1) = pts[0], pts[1]
        elif t >= pts[-1][0]:
            (t0, e0), (t1, e1) = pts[-2], pts[-1]
        else:
            i = next(i for i in range(1, len(pts)) if t <= pts[i][0])
            (t0, e0), (t1, e1) = pts[i - 1], pts[i]
        return e0 + (e1 - e0) * (t - t0) / (t1 - t0)

    # The 8x8 at the reference tilt: the camera's elevation there (past the table's ends, the 8x8 table's shape
    # joined to the end) plus where the 8x8 looks against the camera. mapping/head_geometry.py computes the same.
    _lo, _hi = CAMERA_TILT_ELEVATION_TABLE[0], CAMERA_TILT_ELEVATION_TABLE[-1]
    _t = float(VL53L5CX_TILT_DEG)
    if _t < _lo[0]:
        _cam = _lo[1] + _tof_table_at(_t) - _tof_table_at(_lo[0])
    elif _t > _hi[0]:
        _cam = _hi[1] + _tof_table_at(_t) - _tof_table_at(_hi[0])
    else:
        _cam = next(e0 + (e1 - e0) * (_t - t0) / (t1 - t0)
                    for (t0, e0), (t1, e1) in zip(CAMERA_TILT_ELEVATION_TABLE, CAMERA_TILT_ELEVATION_TABLE[1:])
                    if t0 <= _t <= t1)
    VL53L5CX_TILT_SENSOR_DEG = _cam + VL53L5CX_CAM_PITCH_DEG

# Resolve dependent defaults after installation overrides.
# The dock tag is smaller than the rest (vision/vision_proc.py scales every tag's range by its TAG_SIZES_CM entry).
TAG_SIZES_CM = {**TAG_SIZES_CM, DOCK_TAG_ID: DOCK_TAG_SIZE_CM}
# The person/dog bars of the detection model in use (an unknown PERSON_DETECT_MODEL runs, and is scored as, the SSD;
# vision/persondetect.py logs it).
DETECT_MIN_SCORES = dict(DETECT_MIN_SCORES_BY_MODEL.get(PERSON_DETECT_MODEL, DETECT_MIN_SCORES_BY_MODEL["ssd"]))
PERSON_MIN_SCORE = DETECT_MIN_SCORES["person"]
DOG_MIN_SCORE = DETECT_MIN_SCORES["dog"]
# Household objects: the classes the detector pass reports, the ones mapped as landmarks, the ones marked for the
# session.
if OBJECT_MAP_ENABLE:
    LANDMARK_LABELS = tuple(dict.fromkeys(tuple(LANDMARK_LABELS) + tuple(OBJECT_ANCHOR_LABELS)))
OBJECT_MARK_LABELS = tuple(OBJECT_TEMPORARY_LABELS) if OBJECT_MAP_ENABLE else ()
OBJECT_LABELS = tuple(dict.fromkeys(
    tuple(LANDMARK_LABELS) + OBJECT_MARK_LABELS + (tuple(OBJECT_SEEN_LABELS) if OBJECT_MAP_ENABLE else ())
))

# Resolve the per-model camera intrinsics now that CAMERA_MODEL has its final value (default or
# config_local override). Falls back to the OV5647 entry for an unrecognized CAMERA_MODEL rather
# than raising, since a typo here must not crash startup -- but that fallback silently mismatches
# whatever camera is physically attached, so it's worth grepping the journal for this fallback
# actually firing if AprilTag range/bearing ever looks wrong on a new camera model.
_camera_model_intrinsics = CAMERA_INTRINSICS_BY_MODEL.get(
    CAMERA_MODEL, CAMERA_INTRINSICS_BY_MODEL[CAMERA_MODEL_OV5647]
)
if CAMERA_INTRINSICS_LOCAL:
    _camera_model_intrinsics = {**_camera_model_intrinsics, **CAMERA_INTRINSICS_LOCAL}
_default_capture_size = _camera_model_intrinsics["capture_size"]
CAMERA_CAPTURE_SIZE: tuple[int, int] = CAMERA_CAPTURE_SIZE_OVERRIDE or (
    int(_default_capture_size[0]), int(_default_capture_size[1])
)


def _intrinsics_at_size(entry: dict, size: tuple) -> dict:
    """`entry` as it applies at capture `size`: unchanged, or scaled to its "native_size" (the sensor mode its
    capture_size bins 2x2). Pixel centres: binned pixel i covers native pixels 2i and 2i+1, so c -> 2c + 0.5."""
    native = entry.get("native_size")
    cal = tuple(entry["capture_size"])
    if native is None or tuple(size) != tuple(native) or tuple(size) == cal:
        return entry
    s = native[0] / cal[0]
    assert native[1] / cal[1] == s, "native_size must have the capture_size aspect"
    out = {**entry, "capture_size": tuple(native),
           "fx": entry["fx"] * s, "fy": entry["fy"] * s,
           "cx": (entry["cx"] + 0.5) * s - 0.5, "cy": (entry["cy"] + 0.5) * s - 0.5}
    lens = entry.get("lens")
    if lens is not None:
        out["lens"] = {**lens, "size": tuple(native),
                       "fx": lens["fx"] * s, "fy": lens["fy"] * s,
                       "cx": (lens["cx"] + 0.5) * s - 0.5, "cy": (lens["cy"] + 0.5) * s - 0.5}
    return out


_camera_intrinsics = _intrinsics_at_size(_camera_model_intrinsics, CAMERA_CAPTURE_SIZE)
CAMERA_FX = _camera_intrinsics["fx"]
CAMERA_FY = _camera_intrinsics["fy"]
CAMERA_SENSOR_CX = _camera_intrinsics["cx"]
CAMERA_SENSOR_CY = _camera_intrinsics["cy"]
if CAMERA_ROTATE_180:
    # Pixel (u, v) lands at (W-1-u, H-1-v), principal point included.
    CAMERA_CX = CAMERA_CAPTURE_SIZE[0] - 1 - CAMERA_SENSOR_CX
    CAMERA_CY = CAMERA_CAPTURE_SIZE[1] - 1 - CAMERA_SENSOR_CY
else:
    CAMERA_CX, CAMERA_CY = CAMERA_SENSOR_CX, CAMERA_SENSOR_CY
CAMERA_HFOV_DEG = _camera_intrinsics["hfov_deg"]
CAMERA_VFOV_DEG = _camera_intrinsics["vfov_deg"]
# Raw-lens calibration for the whole-frame undistort (vision/undistort.py), or None for a model
# with no "lens" block. When set, CAMERA_FX..VFOV above describe the UNDISTORTED image.
CAMERA_LENS = _camera_intrinsics.get("lens")
CAMERA_PX_SCALE = CAMERA_FX / CAMERA_PX_REF_FX_BY_MODEL.get(CAMERA_MODEL, CAMERA_FX)
# The neural detectors (person, face; Coral or their CPU fallback) take the frame downsampled by an integer factor
# to at most VISION_DETECTOR_MAX_WIDTH wide; everything else (AprilTag, line follow, appearance, the stream) uses
# the full capture. vision/pipeline.py::detector_image does the downsample; boxes come back in capture pixels.
CAMERA_DETECTOR_FACTOR = next(
    f for f in range(1, CAMERA_CAPTURE_SIZE[0] + 1)
    if CAMERA_CAPTURE_SIZE[0] // f <= VISION_DETECTOR_MAX_WIDTH
    and CAMERA_CAPTURE_SIZE[0] % f == 0 and CAMERA_CAPTURE_SIZE[1] % f == 0
) if CAMERA_CAPTURE_SIZE[0] > VISION_DETECTOR_MAX_WIDTH else 1
CAMERA_DETECTOR_SIZE = (
    CAMERA_CAPTURE_SIZE[0] // CAMERA_DETECTOR_FACTOR, CAMERA_CAPTURE_SIZE[1] // CAMERA_DETECTOR_FACTOR,
)
CAMERA_DETECTOR_PX_SCALE = CAMERA_PX_SCALE / CAMERA_DETECTOR_FACTOR

# The intrinsics are calibrated only at the sizes in the table above. Any
# other CAMERA_CAPTURE_SIZE means every number just resolved is an unverified guess -- loud, not silent,
# per this repo's fail-loud convention (see mapping/map2d.py's SimpleMapper.load()). config.py stays
# dependency-free (no robot_logging import) so this uses stdlib warnings, not get_logger.
if CAMERA_CAPTURE_SIZE != tuple(_camera_intrinsics["capture_size"]):
    import warnings as _warnings

    _warnings.warn(
        "CAMERA_CAPTURE_SIZE={} but CAMERA_MODEL={!r} is only calibrated at {} "
        "-- CAMERA_FX/FY/HFOV_DEG/VFOV_DEG are UNVERIFIED at this resolution. AprilTag range/bearing "
        "math and anything else consuming these constants will be "
        "wrong until tools/lens_calibrate.py is re-run at this size and the result is added to "
        "CAMERA_INTRINSICS_BY_MODEL. Lens undistortion (CAMERA_LENS) is "
        "also OFF at this size -- its maps are size-specific -- so frames are raw barrel-distorted.".format(
            CAMERA_CAPTURE_SIZE, CAMERA_MODEL, tuple(_camera_intrinsics["capture_size"])
        ),
        stacklevel=2,
    )
