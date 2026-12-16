# Documentation/BALANCE_PLAN.md — dynamic drive stability

Status: **Phases 1–3 hardware-validated 2026-09-17, on carpet (worst-case surface) and hardwood,
and now ON by default.** `motion_dynamics.py` ships `StallModel` (Phase 1 demand-relative stall
detection), `PitchEstimator`/`LongitudinalAccelEstimator`/`compute_theta_eff` (Phase 1 theta_eff
telemetry, owned by `navigation/controller.py`, updated every control tick — `robot_telemetry.py`
only reads the result via `get_balance_state()`), `ApproachGovernor` (Phase 2 speed cap from 8x8
forward clearance, `mapping/sweep.forward_clearance_cm`) and `JerkLimiter` (Phase 3 slew-rate
limit on commanded duty, extended to a commanded-stop decel ramp — see below). All four feature
flags (`STALL_DEMAND_RELATIVE_ENABLE`, `BALANCE_TELEMETRY_ENABLE`, `APPROACH_GOVERNOR_ENABLE`,
`JERK_LIMITER_ENABLE`) now default **ON** — validated on real hardware this session, not a
session-temporary flip.

**Phase 3 extended past the original scope** (operator directive, 2026-09-17): manual jog and every
commanded drive primitive (spin/drive/arc) now decelerate smoothly on a *commanded* stop (explicit
stop, jog release, on-target completion), not just mid-move duty changes. This is a new
`_begin_commanded_stop`/`_service_stop_ramp` state machine in `navigation/controller.py`, reusing
`JerkLimiter` as `_stop_ramp_limiter`. It aborts immediately to a hard, instant stop if a forward
hazard appears mid-ramp (`_detect_hazard_for_stop_ramp`) — reverse and spin-tail ramps skip that
check, since neither has forward sensor coverage. **Invariant 3 still holds**: every
FAULT/safety-critical stop still calls `_force_stop_motors()` directly and never goes through the
ramp; only commanded stops are touched.

Five real bugs found by the 2026-09-17 hardware testing were fixed and retested (missing `get_balance_state()`
wrapper, a non-`dt`-aware accel filter now `tau_sec`-based, a jog-release pre-check that hard-zeroed duty before the
stop ramp, `SensorHubProxy` lacking `distance_array_enable` so the governor never engaged, and `STALL_ARM_MIN_IN`
0.3 -> 1.0 so launch creep no longer false-stalls spins).

**Open question #1 (§9) answered**: the 10° derived brake-pitch estimate is directionally
confirmed. Full-resolution InfluxDB query (20ms) during real back-and-forth driving measured true
`pitch_deg` peaks of **-8.23° to +6.39°** (an earlier 0.5s-journal-sampled read of ~-3° was wrong
and retracted) — much closer to the ~10° geometric derivation than track skid alone would explain.
`theta_eff_deg` over the same window swung **-20.96° to +16.33°**, but is still noisy (the
`accel_x_g` estimator, while no longer physically-impossible, is not yet a clean signal) — treat
`pitch_deg` as the trustworthy number for this comparison.

**Open question #2 (§9) answered for the driving case**: `tof(hz=5.2, p95=300.0, late=0)` measured
*while actively driving*, matching the idle measurement almost exactly. No degradation under motion
load, and `APPROACH_MAX_AGE_SEC`'s p95≈300ms assumption needs no retuning.

**Phase 3 before/after (jerk limiter isolated, governor disabled for a clean A/B on carpet)**,
peak `pitch_deg` on a full-duty commanded stop:

| stop type | before (instant) | after (jerk-limited) | reduction |
|---|---|---|---|
| reverse, full duty | -6.0° to -7.8° | -4.8° | ~30-40% |
| forward, full duty | +4.8° | ~1.8-2.5° | ~60% |

**Known remaining gap:** `pitch_deg` drifts slowly while the robot sits stationary (observed -1.5°
to -5° over ~90s) — an uncorrected gyro bias on the pitch channel (the yaw/heading path already
subtracts a bias term; pitch never got the equivalent fix). Only affects the absolute resting
value, not transient swings during a stop/start, which is what this plan optimises. Not fixed this
session — flag before trusting an absolute `pitch_deg` reading taken at rest.

**Not done:** the web UI head-angle/clearance/cap badge Phase 2 mentions (explicitly cosmetic, no
drive effect — skipped, per operator). Phase 4 (proprioceptive surface ID) is not started. Scope
agreed with operator: **Phases 1–4**. Phases 5–6 are recorded at the bottom as deferred, with their
analysis, so the work isn't redone.

This plan touches `navigation/`, the highest-risk area in the repo.

---

## 1. What problem this solves

Two concrete operator-reported failures, plus one goal:

1. **Robo hits walls when it stops suddenly.** The forward safety gate fires at the right distance,
   but the chassis keeps closing on the wall after it.
2. **Starts tip the chassis** on hardwood. Operator assessment: cosmetic — payload does not come out
   of the carry bay.
3. **Goal: carry an open cup of water.** This is the real specification. It is much stricter than
   "don't tip" and it is what the tuning targets should be derived from.

Priority follows from that: **the stop transient is the real problem, the start transient is
cosmetic.** Work that fixes stopping comes first.

### 1.1 Why it hits the wall — the mechanism

The camera + 8×8 head sits at `CAMERA_HEIGHT_CM` = 35.0 / `VL53L5CX_HEIGHT_CM = 33.0`, and
`VL53L5CX_FORWARD_OFFSET_CM = 11.43` forward of the spin centre (re-measured 2026-09-24,
`hardware/HARDWARE.md` §4; this section originally used 39.37 / 38.74 / 10.80). A nose-down pitch of
θ swings that head forward by roughly `33·sin(θ)` cm:

| nose-down pitch | head swings forward |
|---|---|
| 5° | 2.9 cm |
| 10° | 5.8 cm |
| 15° | 8.6 cm |

The 2026-08-01 hardware measurement (brake rather than coast) recorded the
downward pair reading 10.3–11.4 cm with **the wall still 3.9 in / ~9.9 cm off the chassis**. So a
10° brake-induced pitch alone plausibly consumes more than half of the remaining standoff, before
counting track skid.

**This makes the approach governor (Phase 2), not the balance loop, the primary fix for
wall-hitting.** Shedding speed *before* the hard gate fires reduces the skid and the pitch swing
together. That is why Phase 2 outranks Phase 3.

⚠️ The pitch-swing number above is **derived, not measured**. Phase 1 ships the telemetry that
confirms or refutes it. If measured brake pitch turns out to be 3° rather than 10°, the dominant
term is track skid instead and Phase 3's decel shaping matters more than Phase 2's taper. Do not
tune anything against the table above until it has been measured.

### 1.2 The cup-of-water specification

What matters for an open container is not chassis tip angle but the water surface angle relative to
the cup rim:

```
θ_eff  =  atan(a_x / g)  +  chassis_pitch
```

Both terms have the **same sign** during acceleration and during braking, so chassis pitch
compliance makes slosh *worse* than a rigid chassis would. Suppressing pitch therefore helps the cup
directly; it is not merely an anti-tip nicety.

`θ_eff` is one scalar, computable from encoder-derived longitudinal acceleration plus IMU pitch. It
is the single number this plan optimises, and Phase 1 logs it.

**The magnitude budget is comfortably affordable.** Robo is slow:
`DYNAMIC_SPEED_CONTROL_TARGET_FULL_SPEED_IPS = 6.0` in/s = 15.2 cm/s; `MAP_ROAM_SPEED = 0.7` ≈
4.2 in/s ≈ 10.7 cm/s. Holding `θ_eff ≤ 5°` means `a ≤ 0.86 m/s²`, which gives:

| from | stop time | stop distance |
|---|---|---|
| full speed (15.2 cm/s) | 0.18 s | 1.3 cm |
| roam speed (10.7 cm/s) | 0.12 s | 0.7 cm |

A water-safe stop costs under a fifth of a second and about a centimetre. **The entire problem is
that today's stop is a step function** whose deceleration is bounded only by track friction.

**The hard part is resonance, not magnitude** — see §7.1 (deferred Phase 5). Phases 1–4 deliberately
do not attempt slosh cancellation.

---

## 2. Framing: this is not a balancing robot

Robo is a tracked, statically-stable chassis, not an inverted pendulum. There is exactly one
actuator axis (longitudinal wheel torque), and chassis pitch is *caused by* that torque. A loop that
reacts to measured tilt can only ever command less acceleration, and by the time tilt is measurable
the transient is largely over (the event is ~100–200 ms; the control loop runs at
`MAIN_LOOP_SLEEP_SEC = 0.02`).

So this work is **feedforward-dominant**: shape the acceleration so the transient never happens, and
use the IMU to measure the result and trim the budget, not to close a fast loop.

### 2.1 Signal trap — do not use `drivers/tilt.py` for this

`TiltTracker` discards any sample whose gravity magnitude deviates by more than
`gravity_tol_g = 0.25`, and its own docstring names *"braking, a full-PWM launch, an impact"* as the
reason. **It is blind by construction during exactly the events this plan cares about.** It is also
documented as report-only and must not gate motion. Leave it alone.

Use instead:

- **Gyro pitch rate** — rotation about the chassis "left" axis. Raw `gx/gy/gz` are already published
  by `ICM20948Reader.latest()` and already ride in `hub.latest_snapshot()["imu"]`. Immune to linear
  acceleration, no filter lag, and a tip transient *is* a pitch-rate spike.
- **Chassis pitch angle** — integrate that rate, and bound the drift with an accelerometer-derived
  pitch that has the encoder-derived longitudinal acceleration subtracted out. Complementary filter.

`IMU_POLL_HZ = 225.0` is not steady under load (139–172 Hz measured under `robo scan`; open
timebase investigation). That is fine for a 50 Hz consumer, but **every estimator here must
be `dt`-aware**, the way `TiltTracker` already is. A fixed alpha would move its corner frequency
exactly when the robot starts moving.

---

## 3. Constraints that shape the design

- **`EN` is not wired on either MAX14870.** PWM 0% is an active brake, not coast — the chip cannot
  tri-state. Every `stop()` brakes regardless of its `brake=` argument. Software decel shaping is
  the *only* available tool for the stop transient.
- **`_apply_drive()` (`navigation/controller.py:363`) is the single point where
  `motor_driver.drive()` is ever called.** All five command kinds funnel through it, via
  `_apply_corrected_drive` (velocity, arc, drive_distance, arc_distance) or directly (spin).
  `_force_stop_motors()` is a *separate* path. This is load-bearing: hooking the governor and
  limiter at `_apply_drive` means **safety stops bypass them by construction, not by a flag.**
- **The 8×8 runs at 5 Hz.** `VL53L5CX_POLL_HZ = 5.0`, `VL53L5CX_RANGING_FREQ_HZ = 5` — one frame per
  200 ms against a 50 Hz control loop.

  **Measured 2026-09-13, idle** (`[TELEMETRY][sensors]`, `drive=0`, `load≈2.8–3.0`): `tof(hz=5.0)`
  in nearly every window, frame interval `mean` 176–224 ms, `p95` 180–**300 ms**, with occasional
  `hz=2.5` and one `hz=7.4` window. All 64 zones valid. **So the 8×8 is hitting its configured rate
  at idle — it is NOT stuck at half rate.** Do not design around a ~2.5 Hz nominal rate.

  ⚠️ **Still unmeasured: the rate under motion load.** That is the case the governor actually runs
  in, and the comparison is not reassuring — the IMU holds 200–214 Hz at idle against its 225 target
  but has been measured at 139–172 Hz under `robo scan`. Phase 1 must capture `tof(hz=...)` while
  driving, not just at idle.

  At roam speed the robot covers ~2 cm per 200 ms frame, so a taper works comfortably — but size the
  staleness bound off the **p95 of 300 ms**, not the 200 ms nominal. See Phase 2's hold/decay rules.
- **Head orientation policy (operator, 2026-09-13):** Robo never drives forward with the camera not
  facing forward and level, *except* in face-find and line-follow modes. That is what promotes the
  8×8 from "overhead guard" to a usable forward ranger in scan / map / explore / goto during normal
  operation. **It is not an arming condition** — the governor runs unconditionally (Phase 2).
- **`AUTONOMOUS_TILT_MAX_DEG = 105.0`** caps every autonomous downward tilt, applied at each call
  site rather than baked into the constants. It exists because past ~105° on the rebuilt mount the
  8×8 reads floor as obstacles — the failure that made corner escape arc into a known wall twice
  (2026-09-10). Nothing in Phases 1–4 may exceed it. (Only the deferred Phase 6 floor probe would,
  deliberately; see §7.2.)
- **Spin is out of scope.** `motion_ramp.trapezoid_speed` + `SpinRampAssist` are tuned against real
  carpet regressions. Disturbing them reopens the CCW encoder-desync and carpet-stall issues for no
  gain here. The jerk limiter applies to straight and arc drive only.

---

## 4. Invariants

Any implementation that breaks one of these is wrong, regardless of how well it performs.

1. **The forward safety gate does not move, soften, or change.** `_detect_proximity_hazard` and
   `_detect_overhead_hazard` keep their thresholds, their fail-closed behaviour on stale/missing
   proximity data, and their brake-don't-coast stop.
2. **The governor may only ever lower the speed cap.** It can never authorise motion, raise a cap,
   or override a hazard. A *stale* frame decays the cap toward slower, never toward faster.
   Note the deliberate asymmetry with **coverage**: the governor caps on what it sees and never adds
   a cap for *not seeing* (operator decision — see Phase 2). Coverage therefore fails **open**, and
   the fixed forward proximity pair, not the head-mounted 8×8, remains the actual guarantee.
3. **Safety stops are never jerk-limited.** `_force_stop_motors()` is untouched by this plan.
4. **No new interlock on tip state.** This plan adds none, and nothing here refuses to move
   because of measured pitch. (The separate tilt safety stop, TODO §1 / SAF-9, `TILT_STOP_*`,
   2026-11-05, brakes forward motion on the live `tilt_deg`; it is not part of this plan.)
5. **Every new behaviour defaults OFF** in `config.py` on first deploy, and is enabled one phase at
   a time with logs watched.
6. **Displacement bounds are unchanged.** This plan adds no new autonomous travel.

---

## 5. Where the code goes

Following the existing, deliberate convention (`motion_ramp.py`, `robot_jog.py`, `drivers/tilt.py`
are top-level and dependency-free so `test/` can exercise them on a dev box with no robot attached):

| File | New/changed | Contents |
|---|---|---|
| `motion_dynamics.py` | **new**, top-level, dependency-free | Shipped: `PitchEstimator`, `LongitudinalAccelEstimator`, `compute_theta_eff`, `StallModel`, `ApproachGovernor`, `JerkLimiter`. `SurfaceProfile` is Phase 4, not yet added. Pure math; every tunable arrives as an argument. No config/hardware imports. |
| `mapping/sweep.py` | changed | `forward_clearance_cm()` added beside `detect_forward_overhead_hazard()`, sharing the same projection |
| `navigation/controller.py` | changed | Owns `PitchEstimator`/`LongitudinalAccelEstimator` (updated every tick via `_update_balance_estimate`, exposed via `get_balance_state()`); governor+limiter hooked at `_apply_drive` (`_approach_governed_speeds`/`_jerk_limited_drive`); demand-relative stall check (`_demand_relative_stall`) wired as a flagged alternate path in `_handle_drive_distance`/`_handle_arc_distance`/`_handle_spin`, the absolute checks are unchanged when the flag is off. |
| `drivers/encoders.py` | **not touched** | The demand-relative stall integral (`applied_duty * full_speed_ips * dt`) needed no encoder-specific helper; it lives entirely in `motion_dynamics.StallModel` + `navigation/controller.py`'s wiring. |
| `config.py` | changed | `BALANCE_*`, `APPROACH_*`, `JERK_LIMITER_*`, `STALL_*`, `IMU_GYRO_AXIS_PITCH` constants added. `SURFACE_*` (Phase 4) not yet added. Phases 1–3 flags default ON after 2026-09-17 hardware validation; see status banner. |
| `test/test_motion_dynamics.py` | changed | unit coverage for all six `motion_dynamics.py` pieces above |
| `test/test_forward_clearance.py` | **new** | unit coverage for `forward_clearance_cm()`, cross-checked against `detect_forward_overhead_hazard()` for agreement |
| `robot_telemetry.py` | changed | `publish_balance_telemetry` publishes θ_eff/pitch/pitch-rate/a_x/applied-duty, reading `navigation.controller.get_balance_state()` rather than owning its own estimator pair. Clearance/cap/stall-ratio are NOT separately published yet — only present in the `navigation` fault-detail dicts (stall) and not published to InfluxDB at all (governor cap). |
| `robotmain.py` | changed | passes `get_balance_state_fn=navigation.get_balance_state` into `start_sensor_telemetry_loop` |

---

## 6. The phases

### Phase 1 — demand-relative stall detection (+ instrumentation)

**Why first:** it is the enabler. Every later phase changes the acceleration profile, and today's
stall detectors are **absolute**, so a gentler ramp false-trips them:

- `PRIMITIVE_DRIVE_STALL_MIN_PROGRESS_IN = 0.20` within `PRIMITIVE_DRIVE_STALL_WINDOW_SEC = 0.75`
  (`_handle_drive_distance`, `_handle_arc_distance`)
- `SPIN_STALL_MIN_PROGRESS_IN = 0.10` within `SPIN_STALL_WINDOW_SEC = 0.4` (`_handle_spin`)

The codebase already knows this shape of problem: `in_launch` swaps in
`MOTION_LAUNCH_TIMEOUT_SEC = 1.5` precisely because the launch ramp has not moved much yet. That is
a one-off patch for one phase. Generalise it.

**The change:** make the detector consume the same profile the ramp generates.

```
expected_in  =  ∫ applied_duty · DYNAMIC_SPEED_CONTROL_TARGET_FULL_SPEED_IPS · dt
stall        =  (measured_in / expected_in) < STALL_PROGRESS_RATIO
                 armed only once expected_in > STALL_ARM_MIN_IN
```

A slow ramp produces low expected progress, so it cannot false-trip — immune to ramp shape **by
construction**. The machinery already exists in `WheelSpeedEstimator`.

Notes:
- `drive_velocity` (jog/voice) has **no** stall guard today, only the TTL deadman. Phase 1 does not
  add one — out of scope, and the deadman is the hard floor.
- Retiring the `in_launch` special case is a *goal*, not a requirement. Keep it until the
  demand-relative detector is proven on carpet, then remove it in a separate commit.
- Carpet is the regression surface. A stall that no longer fires is as much a bug as one that fires
  early — `MOTION_LAUNCH_*` exists to protect the motor driver from a held stall at high PWM (the
  2026-07-12 TB6612 death). **Do not let this change weaken that bound.**

**Also ships in Phase 1, no behaviour change:**
- `PitchEstimator` in `motion_dynamics.py`, fed from the existing `snapshot["imu"]`.
- Telemetry: `θ_eff`, pitch rate, pitch angle, encoder-derived `a_x`, applied duty, at control-loop
  rate, through the existing `robot_telemetry.py` path.
- **8×8 frame rate under motion load** — idle is already measured (§3); the driving case is not, and
  Phase 2's taper distances and staleness bound depend on it.

**Risk:** medium. It changes when a real stall is declared. **Validation:** unit tests against
recorded carpet/hardwood traces first, then `robo drive` on both surfaces, then `robo scan` on
carpet watching for both false stalls and missed ones.

**Exit criteria:** a full `robo scan` session on deep pile with no false stall, and a deliberately
blocked drive still faulting within the old window.

---

### Phase 2 — approach governor

**Why second:** it is the primary fix for the reported wall-hitting (§1.1), and it is independent of
the balance work.

**The sensor split:**

- **8×8 = long-range governor input.** At 33.0 cm height and about level at the scan tilt (tilt 100
  measures −0.8°, 2026-09-24) it sees an 8–42 cm tall obstacle out to metres.
- **Proximity pair = short-range hard gate**, unchanged. `SCAN_STOP_DISTANCE_IN = 4.72` ≈ **12 cm**
  is far too late to shed speed from — that is precisely why the governor is needed.

**The code change is small.** `detect_forward_overhead_hazard` already does the exact projection:
zones → robot frame (x forward, y lateral, z height), corridor test at
`SCAN_OVERHEAD_HALF_WIDTH_CM = 12.0`, height band `SCAN_OVERHEAD_MIN/MAX_HEIGHT_CM` = 8–42 cm —
which is essentially the whole collision volume, not just overhangs. Add a sibling
`forward_clearance_cm()` that shares the projection, drops the `x <= stop_distance_cm` bound, and
returns **minimum forward x** instead of a boolean. Sharing the projection is what stops the two
from drifting apart.

**Taper:** full speed beyond `APPROACH_TAPER_FAR_CM`, falling to `APPROACH_CREEP_SPEED` at
`APPROACH_TAPER_NEAR_CM`, with the existing hard gate untouched below that. Starting points to
tune from (**after** the real frame rate is measured): far ≈ 100 cm, near ≈ 25 cm, against the
12 cm proximity stop and the 28 cm `SCAN_OVERHEAD_STOP_DISTANCE_CM`.

**5 Hz rules (non-negotiable):**
1. The cap is **held** between frames and rate-limited on release — the governor cannot chase a 5 Hz
   signal at 50 Hz. One 8×8 frame spans ~10 control ticks.
2. **A stale frame never raises the cap.** Staleness decays toward slower, same fail-closed posture
   as `PROXIMITY_MAX_AGE_SEC`.
3. Size the staleness bound off the **measured p95 of 300 ms**, not the 200 ms nominal, or the
   governor will declare staleness during normal operation. Re-check once the under-load rate is
   measured in Phase 1.

**Pitch compensation — the coupling that makes this work.** `zone_to_robot_xyz` takes
`tilt_sensor_deg` derived from the commanded servo angle, which assumes the **chassis** is level.
But this whole project exists because the chassis pitches under braking. A 10° nose-down swings the
boresight from −10° to −20°, floor hits jump inward, and that reads as a phantom obstacle exactly
when the robot is braking. So:

```
tilt_sensor_deg = sensor_elevation_deg(servo_tilt) + chassis_pitch_deg
```

One extra term, using Phase 1's estimator. **This is why Phase 1 precedes Phase 2.**

**Scope: manual and autonomous both** (operator decision, 2026-09-13). `_apply_drive` is the single
funnel, so this is one hook, not five. It matches existing policy — manual jog and manual arcs are
already gated the same way behaviours are.

**Head off-boresight (operator decision, 2026-09-13 — option "c"): the governor is ALWAYS ON,
regardless of pan/tilt.** There is no arming condition and no orientation check. It caps on whatever
the 8×8 can see, projected through the **live** pan/tilt angles, which
`_detect_overhead_hazard` already threads correctly today: *"an off-forward head does not produce
wrong hits — it produces fewer."* The governor inherits that property, so it degrades gracefully and
honestly rather than lying.

⚠️ **This means coverage fails OPEN, deliberately.** An empty corridor is ambiguous between "clear"
and "not looking": with the head forward it genuinely means clear; with the head panned away it
means blind, and the governor will report high clearance and apply no cap. That is the accepted
consequence of the operator's decision — driving with the camera turned away is the driver's
responsibility, and the software neither compensates for it nor penalises it. **The fixed forward
proximity pair is unaffected by head angle and remains the actual safety guarantee**; the
head-mounted 8×8 is an additional layer that happens to be pointed somewhere else.

Do not "fix" this later by adding a cap when the head is off-boresight without asking — it is a
decision, not an oversight.

Two consequences that fall out for free:
- **Line-follow needs no special case.** At `LINE_FOLLOW_TILT_DEG = 145.0` the sensor elevation is
  ≈ −55°, so every ray lands on the floor, every hit projects to z ≈ 0, and all of them are rejected
  below `SCAN_OVERHEAD_MIN_HEIGHT_CM = 8.0`. No hits, no cap, no behaviour change — while a genuine
  20 cm obstacle at ~40 cm ahead *is* still caught. The height band does the right thing on its own.
- **Face-find** likewise caps only on what is genuinely in the forward corridor at that head angle.

The head angle **is** surfaced — an informational badge in the web UI alongside clearance and the
current cap — but it has **no effect on drive**.

**Risk:** medium — it changes speed during normal driving. **Validation:** `forward_clearance_cm()`
unit-tested against recorded 8×8 frames first; then stationary `robo cam`-driven checks that
clearance tracks a hand-held target; then a slow manual approach to a wall; then `robo scan`.

**Exit criteria:** a manual full-speed approach to a wall arrives at the hard gate having already
shed speed, and the chassis stops without contacting the wall. That is the reported bug, tested
directly.

---

### Phase 3 — jerk-limited decel shaping

**Why third:** fixes the stop transient itself, once Phase 2 has already removed most of the energy
and Phase 1 has stopped the stall detector from objecting.

Insert a `JerkLimiter` at `_apply_drive` bounding `d(duty)/dt` — an S-curve rather than today's
linear trapezoid, so the *acceleration* is continuous, not just the velocity. Straight and arc drive
only; **spin excluded** (§3).

Decel is the priority; accel is cosmetic per the operator, and it gets the limiter for free.

**The existing decel story, for context:**
- `MOTION_RAMP_DOWN_IN = 3.0` applies to *distance-terminated* moves only.
- `drive_velocity` is **accel-ramped only, on purpose** — `_velocity_ramp_scale()` documents that
  "every way one of these commands ends is a stop that must be immediate."

**Phase 3 must not silently reverse that decision.** The resolution: a *commanded* stop gets a short
jerk-limited decel; a *safety* stop stays immediate, because it never goes through `_apply_drive`
(§3). Make that explicit in code and comments — the distinction is the whole safety argument.

`JOG_DRIVE_SPEED = 1.0` (full PWM, by operator decision) is the most transient-prone case and the
one to test hardest.

**Risk:** medium-high — this is the phase that changes how every commanded stop feels, and it
lengthens stopping distance by ~1 cm. **Validation:** measure `θ_eff` before and after on both
surfaces; confirm the safety-stop path is bit-for-bit unchanged.

**Exit criteria:** measured peak `θ_eff` on a commanded stop at `JOG_DRIVE_SPEED` falls below the
Phase 1 baseline by a margin worth the added stopping distance, on hardwood.

**Extended 2026-09-17 (operator directive), hardware-validated:** the plan above only smoothed
mid-move duty changes; the operator asked that a commanded stop itself also ramp down, for jog,
spin, drive, and arc alike, with an 8×8-aware and hazard-aware override. Implemented as
`_begin_commanded_stop`/`_service_stop_ramp` in `navigation/controller.py` — see the status header
for the mechanism and the measured before/after `pitch_deg` numbers. This does not reopen the
Phase 3 scope note above: safety stops still call `_force_stop_motors()` directly and are still
bit-for-bit unchanged.

---

### Phase 4 — proprioceptive surface identification

**Why fourth:** per-surface profiles, without adding a sensor.

Robo already measures the thing that matters: commanded duty versus measured ips, via
`WheelSpeedEstimator` and `SpinRampAssist`. Hardwood gives high ips per unit duty and a fast rise;
carpet gives low ips per duty and a sluggish one. That is free, needs no head movement, identifies
within the first ~0.3–0.5 s of a move, and measures **traction** — which is what the transient
actually depends on, rather than what the floor looks like.

Output: a `SurfaceProfile` selecting accel/decel limits and governor taper distances. Persist the
last identified profile so the next move on the same floor starts correctly.

**This is also the only thing in Phases 1–4 that catches a mid-drive surface transition** — a rug
edge, hardwood → carpet. A camera cannot, without stopping (§7.2).

**Payload is a separate axis.** No surface classifier catches a changed centre of gravity in the
carry bay; only the IMU does. Phase 4 does *not* attempt payload estimation — that is the natural
Phase 5 extension, and `θ_eff` telemetry from Phase 1 is what would drive it.

**Risk:** medium. **Validation:** log the classification across both surfaces for a full session
before letting it select anything; confirm it does not oscillate at a rug boundary.

---

## 7. Deferred — analysis recorded so it isn't redone

### 7.1 Phase 5 — "cup mode": slosh resonance and input shaping

A cup of radius ~4 cm has a first slosh mode at `ω² = (1.841·g/R)·tanh(1.841·h/R)` ≈ **3.4 Hz**,
period **≈ 0.30 s**. A wider mug (R ≈ 5 cm) gives ≈ 3.0 Hz, period ≈ 0.33 s.

**Current values sit in the excitation band:**

| constant | value | vs. slosh period |
|---|---|---|
| `VELOCITY_RAMP_DRIVE_UP_SEC` | 0.5 s | 1.7× |
| `MOTION_RAMP_DOWN_IN = 3.0` in at ~4.2 in/s | ~0.7 s | ~2.3× |

A ramp a couple of periods long is close to the worst case — it pumps the mode rather than avoiding
it. Two ways out:

1. **Ramps ≥ 5× the period** (~1.5 s). Robust, no frequency knowledge needed, sluggish.
2. **Input shaping** (ZV / ZVD) — a fixed FIR on the commanded duty that cancels residual
   oscillation with a much shorter total move. ZV needs the frequency within ~10–15%; slosh
   frequency depends on cup radius and fill depth, which are unknown. ZVD is more robust for one
   extra period of delay.

Recommendation when this is picked up: **opt-in "cup mode", not the default**, with a tighter
`θ_eff` budget and ZVD shaping. Phases 1–4 deliberately make no attempt at slosh cancellation, and
Phase 3's S-curve should be checked against the table above so it does not land at ~0.3 s.

### 7.2 Phase 6 — camera floor classification

Two complementary mechanisms, both deferred:

- **Head-down probe** (operator's proposal): log the current pan/tilt, move to look at the floor,
  assess, restore. `scan_sectors()` already establishes this pattern, restoring tilt in a `finally`
  — config.py warns that "leaving the head down silently breaks the forward overhead guard."
  Two constraints: it must be **stopped-only** — the 8×8 rides the same head, and because coverage
  fails open (Phase 2) a head-down probe produces no hits, hence *no cap*, which would read as "all
  clear" at exactly the wrong moment; and at ~140–145° it would be the **only** autonomous call site
  exceeding `AUTONOMOUS_TILT_MAX_DEG = 105.0`, so it needs its own named constant documented as a
  deliberate exception, or a future reader will "fix" it as a bug. A head lease is also needed so a
  floor probe and a mapping hazard sweep cannot fight over the servos.
- **In-frame floor band — likely the better primary.** At the normal roam pose (camera ~35.0 cm, and
  at tilt 100 the camera aims about +0.9° — measured 2026-09-24; this was first worked out assuming
  39.37 cm and −10°, which put the floor in the bottom quarter of the frame from 68 cm) with the
  OV9281's `VFOV = 40.4°`, the frame spans −19.3° to +21.1°, so the bottom edge meets the floor at
  **~96 cm** ahead. **Only the bottom ~17% of a forward frame is floor, 96–150 cm ahead** — a few
  degrees of down-tilt buys it back (tilt 105, still inside `AUTONOMOUS_TILT_MAX_DEG`, brings the
  bottom edge in to ~76 cm). Still no latency, works while driving, and it is *look-ahead*: it
  reports the surface about to be reached, not the one under the tracks.
  Cost: that band is oblique and foreshortened, texture scale varies with distance, and the OV9281
  is monochrome, so it needs per-distance-band normalisation and is a harder classification than a
  flat nadir patch.

Intended division of labour: probe = clean reference sample that calibrates the classifier;
in-frame band = free continuous look-ahead; Phase 4's encoder response = ground truth.

---

## 8. Validation order

Safest first, at every phase, following the validation order in `AGENTS.md`. Plan-specific points:
`motion_dynamics.py` is dependency-free, so unit tests against recorded traces run on the dev box
with no robot attached; live motion happens last, in a known-safe area, hardwood first (predictable)
and then carpet. Each phase merges to `main` separately; do not stack unvalidated phases.

---

## 9. Open questions

1. ~~Is the 10° brake pitch real?~~ **Answered 2026-09-17, hardware**: yes, directionally — measured
   peak `pitch_deg` of -8.23° to +6.39° during real driving (20ms-resolution InfluxDB query),
   close to the geometric derivation. See status header for the full before/after.
2. ~~What is the 8×8's actual frame rate?~~ **Answered for idle, 2026-09-13** (5.0 Hz nominal, p95
   300ms) **and for driving, 2026-09-17**: `hz=5.2, p95=300.0, late=0` under active motion — no
   degradation, no retuning needed.
3. **How much extra stopping distance is acceptable?** ~1 cm for a water-safe stop looks cheap, but
   it is spent against the same standoff budget the wall-hitting problem is already losing. Not
   directly measured this session — the jerk-limited stop's added distance was not isolated from
   the approach governor's own speed reduction.
4. **Does the carry bay need a fixture for the cup?** Out of scope here — noted because a non-slip
   pad changes the problem far more cheaply than any control law.
5. **New, from this session:** the resting-state `pitch_deg` gyro-bias drift (-1.5° to -5° over
   ~90s stationary) is unfixed — needs the same bias-subtraction treatment the yaw/heading path
   already has.
