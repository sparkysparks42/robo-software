# IMU Heading Subsystem

A reference for how robot1 turns raw ICM-20948 gyro/accelerometer samples into a heading estimate
— the sampling loop, the bias calibration, the integration math, the stationary-gated deadband,
and where the result actually goes. Written for someone who has never read this code before.

This reference describes the current implementation. Values in `config.py` are authoritative.
For open work see `Documentation/TODO.md`.

## 1. Overview

Heading (yaw) accuracy underpins almost everything the robot does autonomously: `goto` needs it to
drive toward a target, `relocalize` needs it to interpret an AprilTag sighting, and the map needs
it to lay down consistent geometry as the robot moves. Heading comes from two genuinely different
places on this hardware, and confusing them is the single easiest mistake to make in this
subsystem:

- **The chassis's physical rotation**, when driven by a commanded spin, is governed by the
  **encoder** (`SPIN_ENCODER_INCHES_PER_DEG_CW/CCW`) — see §10.
- **The software's continuously-running belief about which way the robot is facing** — the thing
  the map and `goto` actually consume — comes from the **gyro**, integrated in the background on
  every sample, all the time, independent of whatever command is or isn't running.

This document is about the second one: the gyro-based heading estimate, built in
`drivers/ICM20948.py`, gated by `drivers/imu_stationary.py`, and consumed through
`mapping/motion_estimator.py`.

The one-paragraph mental model: a background thread reads the gyro at 225 Hz, converts each raw
sample to degrees/second, subtracts a slowly-tracked bias, and adds `rate * dt` to a running total
— unless the sample is small enough to be noise, in which case it's dropped instead of integrated.
"Small enough to be noise" is a moving target: a tiny threshold while the robot might be turning,
and a much larger one once an independent stationary-detector has confirmed it definitely isn't.

## 2. Hardware & sampling

The IMU is an ICM-20948 (`drivers/qwiic_icm20948.py`), read through `drivers/ICM20948.py`'s
`ICM20948Reader`, a background thread with a thread-safe latest-sample cache.

**Two sampling modes**, selected by whether an interrupt waiter is supplied:

- **Poll-driven** (the historical default): a fixed-period loop calls `dataReady()`/`getAgmt()` on
  a `1/poll_hz` cadence, backing off by `IMU_IDLE_SLEEP_SEC` when no sample is ready yet.
- **Interrupt-driven** (`IMU_INT_ENABLE`, Documentation/plan-archive/TIMEBASE_PLAN.md Step 1): the reader thread instead
  blocks on the ICM-20948's data-ready GPIO interrupt (`IMU_INT_GPIO_LINE`, BCM 7 / physical pin
  26), bounded by `IMU_INT_WAIT_TIMEOUT_SEC` so shutdown stays responsive and a dead interrupt
  degrades to periodic warnings instead of a silently stuck thread. **Note:** the config comment
  above `IMU_INT_ENABLE` still says "OFF by default — NOT YET VALIDATED ON HARDWARE," but the live
  value is `True`. That comment appears stale rather than the value being wrong, but it's worth
  confirming rather than assuming either way if this ever matters to you.

**`IMU_POLL_HZ = 225.0`** — chosen for timing headroom (`Documentation/plan-archive/TIMEBASE_PLAN.md`) and because it's an
*exact* match to the chip's ODR generator (`rate = 1125 / (1 + GYRO_SMPLRT_DIV)`; DIV=4 → 225.0
exactly, vs. 200 Hz's closest achievable 187.5 Hz). This rate has a real history worth knowing:
225 Hz was tried once, caused a genuine regression under real motion load (encoder gaps up to
123 ms, a proximity-stale safety stop), got reverted, and the actual root cause turned out to be
`drivers/i2c_mutex.py`'s shared-bus lock starving a lower-priority thread — not a bus-bandwidth
ceiling. Once that lock was made fair (`_FairLock`), 225 Hz was re-validated clean and re-enabled,
same day (2026-08-25). **The lesson that matters going forward: `IMU_POLL_HZ` is coupled to other
constants that were tuned at whatever rate was active when they were measured** — see §11's
"poll-rate-coupled" column, and §5/§6 for two real examples that bit this exact codebase a month
apart.

**Raw → physical units:**
- `IMU_GYRO_LSB_PER_DPS = 131.0` — the chip's raw-count-to-degrees/second sensitivity at its
  configured full-scale range.
- `IMU_ACCEL_LSB_PER_G = 16384.0` — same idea for the accelerometer, at ±2g FSR.
- `IMU_HEADING_SIGN = 1.0` — "keep IMU/map heading in standard math convention: +deg = CCW." This
  sign is applied once, early, to every sample (`signed_dps = heading_sign * gz_dps`), so
  everything downstream (the deadband, the CW/CCW scale selection, the accumulator) already lives
  in this convention.

## 3. Data flow (per sample)

```mermaid
flowchart TD
    A["ICM20948 sensor: dataReady + getAgmt"] --> B["Raw sample: gz_raw, ax/ay/az_raw"]
    B --> C{"Bias converged?<br/>bias_count >= IMU_BIAS_SAMPLES"}
    C -- "No" --> D{"Gate present and quiet?"}
    D -- "Yes or no gate" --> D1["Accumulate into bias average"]
    D -- "No (real motion mid-calibration)" --> D2["Reject/restart the average"]
    C -- "Yes" --> E["gz_dps = (gz_raw - gz_bias_raw) / IMU_GYRO_LSB_PER_DPS"]
    E --> F["signed_dps = IMU_HEADING_SIGN * gz_dps"]
    F --> G["StationaryGate.update(ax, ay, az, gz, dt)"]
    G --> H{"gate.is_stationary()?"}
    H -- "Yes" --> I["active deadband = IMU_STATIONARY_DEADBAND_DPS (7.0)"]
    H -- "No / no gate" --> J["active deadband = IMU_GYRO_DEADBAND_DPS (0.08)"]
    I --> K{"abs(signed_dps) >= active deadband?"}
    J --> K
    K -- "No" --> L["Sample dropped: no heading change"]
    K -- "Yes" --> M["scale = YAW_SCALE_CCW if signed_dps>=0 else YAW_SCALE_CW"]
    M --> N["heading_deg += signed_dps * scale * dt<br/>heading_deg_total += same"]
    H -- "Yes" --> P["_nudge_bias(): slow, bounded EMA toward gz_raw"]
    N --> Q["MotionEstimator (background thread)"]
    Q --> R["mapping pose fusion"]
    Q --> S["telemetry / robo get-status"]
```

Everything in this diagram happens inside `ICM20948Reader.poll_once()`, under one lock, once per
sample — there is exactly one implementation of bias tracking, heading integration, and tip
detection, shared by both the poll-driven and interrupt-driven sampling loops (and by
`tools/imu_drift_test.py`'s offline harness), so the two paths can never silently drift apart.

## 4. Gyro bias calibration

The gyro's zero-rate output isn't actually zero — every chip has a bias that must be measured
before its rate readings mean anything.

- **Startup averaging**: the first `IMU_BIAS_SAMPLES` (2250, ≈10 s at 225 Hz) accepted samples are
  averaged into `gz_bias_raw`. Heading is **not** integrated at all until this converges — early
  startup transients would otherwise corrupt the very first samples of the accumulator.
- **Reject/restart on motion mid-calibration**: if a `StationaryGate` is present and reports real
  motion partway through the startup average, the partial average is discarded and calibration
  restarts from zero, rather than splicing pre- and post-motion samples into one contaminated mean.
- **Continuous post-convergence nudge** (`_nudge_bias`): once converged, the bias keeps getting
  slowly corrected — but *only* on samples where the gate confirms stillness, and even then only by
  a bounded step per call (`IMU_STATIONARY_BIAS_MAX_RATE_DPS_PER_SEC`, rate-limited independently of
  the EMA time constant `IMU_STATIONARY_BIAS_TAU_SEC`, so neither a short tau nor one bad sample can
  yank the bias). This never touches heading — only the value the *next* sample's integration will
  subtract — so there's no discontinuity for anything downstream to notice.
- **Manual recalibration** (`robo imu recal`, `IMU_RECAL` FIFO token): restarts the startup average
  from scratch. Does not zero heading. Requires the robot to be held still for the calibration
  window (~10 s at 225 Hz).
- **Staleness** (`bias_needs_recal`): flips true once either `IMU_STATIONARY_RECAL_MOTION_SEC`
  (120 s of accumulated *motion* time since the last bias update — the primary signal, since bias
  error only costs anything while it's actively being integrated) or
  `IMU_STATIONARY_RECAL_MAX_AGE_SEC` (600 s wall-clock, a backstop for things like thermal drift
  during a long borderline-never-quite-stationary stretch) is exceeded. One live wiring
  (`navigation/runtime.py::hold_for_gyro_recal`, "wiring B") stops and holds still for
  `IMU_STATIONARY_RECAL_HOLD_SEC` (3.0 s) when this fires, to force a clean stationary window. Every
  driving behavior calls it the same way: before each route move (goto, explore, scan, security,
  Halloween, AprilTag search, via `navigation/route_follow.py`) and before each steering command
  (follow-me, face follow, line follow, the tag approach, the Halloween chase) — see
  `test/test_gyro_recal_hold.py`.

## 5. Heading integration math

```
gz_dps      = (gz_raw - gz_bias_raw) / IMU_GYRO_LSB_PER_DPS
signed_dps  = IMU_HEADING_SIGN * gz_dps
scale       = IMU_YAW_SCALE_CCW if signed_dps >= 0 else IMU_YAW_SCALE_CW
inc         = signed_dps * scale * dt          # only if |signed_dps| clears the active deadband
heading_deg        += inc   # consumable delta, drained by pop_heading_delta_deg()
heading_deg_total  += inc   # free-running total, never drained, for telemetry
```

This is **rectangular (Euler) integration** — each sample's rate is held constant over its
measured `dt`, not averaged with the previous sample (trapezoidal). `dt` is the real measured gap
between samples (capped at `max_abs_dt_sec` against a stalled read), not a fixed `1/poll_hz`, so a
late or dropped sample doesn't lose area — measured `dt` preserves it. What *does* cost real angle
is a sample where the "latest rate" genuinely doesn't represent everything that happened during the
gap (e.g. queued interrupt edges collapsing to one register read), which is a data-loss problem, not
an integration-method problem.

**Why CW and CCW get separate scale constants** rather than one shared multiplier: real
sensor sensitivity error isn't guaranteed symmetric across rotation direction, and this codebase's
own measurement history bears that out — every calibration pass to date has found CW and CCW
sitting at slightly different values, never identical.

**Current values** (retuned 2026-09-24 via `tools/spin_calibrate.py`-style ground-truth
measurement — physically returning the robot to a known start heading over N repeated 360°
spins, then dividing the accumulated error by N, *not* trusting the robot's own reported
over/undershoot):

| Constant | Value | Last measured |
|---|---|---|
| `IMU_YAW_SCALE_CW` | 1.0043 | 2026-09-24 |
| `IMU_YAW_SCALE_CCW` | 1.0042 | 2026-09-24 |

**Why they needed re-measuring**: the previous values (1.0015 / 1.0089, from 2026-07-24) were
measured while `IMU_POLL_HZ` was 100. The rate moved to 225 on 2026-08-25 — a full month before
anyone re-validated the scale constants against it. `IMU_YAW_SCALE_CW/CCW` is **not** a fixed
property of the sensor; it's a fitted correction for whatever the raw gyro's effective sensitivity
happens to be *at the currently configured sample rate and deadband*, and both of those changed
without triggering a re-measurement. **Any future `IMU_POLL_HZ` change should be followed by a
fresh ground-truth spin calibration**, not an assumption that the old scale still applies.

Before committing the small 2026-09-24 correction, the CW/CCW *label mapping itself* was verified
against real hardware with a deliberately wrong pair of values (0.900 / 1.100) — this codebase has
a history of exactly this kind of label/wiring mismatch elsewhere (motor left/right, VL53 zone
columns), so the mapping was confirmed rather than assumed: CW under-read to ~320° as predicted,
CCW over-read to ~390° as predicted, confirming the constants are wired to the physical directions
their names claim.

## 6. The two-tier deadband

A raw gyro never reads exactly zero even at rest — there's always some sample-to-sample noise.
Left unfiltered, that noise integrates into steady heading drift over time even when the robot
never moves. A **deadband** fixes this by dropping any sample whose corrected rate is smaller in
magnitude than a threshold, on the theory that anything that small is noise, not real rotation.

There are two of them, applied to the *same* integration step, chosen per-sample:

| Constant | Value | Applies when |
|---|---|---|
| `IMU_GYRO_DEADBAND_DPS` | 0.08 | Always, unless the stationary one below is active |
| `IMU_STATIONARY_DEADBAND_DPS` | 7.0 | Only once `StationaryGate.is_stationary()` is `True` |

**Why not just one, bigger deadband?** That was the first thing considered and rejected. The real
gyro noise floor while genuinely still measures ~1.4–1.8 dps (std). `0.08` is far too small to
touch that at all — it was effectively a no-op the whole time, which is exactly why stationary
drift (§12) measured a real -4.47 deg/min before this feature existed. But raising the *base*
deadband to noise-floor size would also start discarding real slow rotation during a spin's
ramp-up/coast-down tail — exactly the accuracy the CW/CCW retune in §5 depends on. A single global
value can't satisfy both "reject noise while still" and "keep every degree of a real slow turn."

**The fix**: apply the big deadband *only* once an independent detector — `StationaryGate` (§7) —
has confirmed real stillness, using its own windowed-variance classification and hysteresis dwell,
not just "is this one sample small." The instant real motion is detected, the tiny base deadband
takes back over, so spin/motion integration is never touched by this feature at all.

**Why `7.0` and not `2.5`**: the first-pass value (2.5, chosen to match `IMU_STATIONARY_GYRO_STD_DPS`)
measured GOOD but not zero (0.15–0.52 deg/min). The reason is a subtle statistics mismatch:
`IMU_STATIONARY_GYRO_STD_DPS` is a threshold on a **windowed standard deviation** — a property of
many samples together. `IMU_STATIONARY_DEADBAND_DPS` is applied per **instantaneous sample**. A
window can have a well-behaved std of ~1.6–1.8 while individual samples within it routinely spike
past 2.5 (roughly 1.4σ out, which is ~10–15% of samples for a near-Gaussian process) — and each one
still cleared a 2.5 deadband and got integrated, even inside a correctly-classified stationary
window. Raising to 7.0 (~4x the observed noise ceiling) closed that leak; a clean 60s
`imu_drift_test.py` run afterward measured exactly `0.00 deg/min`. This value is safe to set
aggressively high — much higher than the gate's own classification threshold — specifically
because it is fully decoupled from real-motion sensitivity: real disturbances tested this session
spiked the gate's own gyro-std reading into the teens-to-50s, an order of magnitude clear of even
this raised deadband.

**Why not a high-pass filter on the output heading instead?** Considered and rejected. Heading is
an integrated, position-like quantity, not a rate. A real, deliberate slow turn and slow drift look
*identical* in the frequency domain — both are low-frequency changes in heading. A high-pass
filter's entire job is to reject low-frequency content, so it can't tell "this is spurious drift"
from "this is a real slow turn that should stick"; it would decay both back toward zero over time.
The textbook-correct place to fight integration drift is upstream, on the rate signal before
integration (this deadband/gating approach), or via a periodic *absolute* reference that resets
the accumulated error entirely — see §10's AprilTag correction, which is what this system actually
relies on for the long-run case a deadband can never fully solve.

## 7. StationaryGate state machine

`drivers/imu_stationary.py::StationaryGate` answers one question every sample: is the chassis
confidently at rest right now? It says nothing about what to *do* with that answer — `ICM20948.py`
uses it to gate bias calibration/tracking (§4) and deadband selection (§6); nothing in the gate
itself touches heading or motion.

**Why variance, not raw value**: the gyro's bias is unknown at the point this runs (that's the
whole reason it needs calibrating), so "is `gz` close to zero" isn't a usable test — a biased `gz`
can sit anywhere. Variance over a short window is bias-agnostic: it measures how much the signal is
*moving around*, regardless of where it's centered.

**The math**, per sample: an EMA of `x` and `x²` is kept for both the gyro rate (dps) and the
accelerometer norm (`sqrt(ax²+ay²+az²)`, in g — all three axes combined into one magnitude), with a
dt-aware alpha (`dt / (tau + dt)`, `tau` = `IMU_STATIONARY_VARIANCE_TAU_SEC` = 0.3s) so the filter's
effective corner frequency doesn't shift as the sample rate itself varies under load. Variance is
`E[x²] − E[x]²`; std is its square root.

**"Quiet"** requires both `gyro_std <= IMU_STATIONARY_GYRO_STD_DPS` (2.5) and
`accel_std <= IMU_STATIONARY_ACCEL_STD_G` (0.02). Once a real bias estimate exists (i.e. not during
startup bootstrap), quiet *additionally* requires the EMA-filtered rate, corrected against that
bias, to also sit under the same threshold — pure variance alone can't distinguish a real, smooth,
constant-rate rotation from a fixed unknown offset; both look like zero variance. This is the
audit's explicit "critical false-stationarity test": a slow deliberate turn must never be allowed
to look stationary just because it's smooth.

```mermaid
stateDiagram-v2
    [*] --> Moving
    Moving --> QuietCandidate: quiet test passes (variance under threshold,<br/>plus corrected-rate check once bias is known)
    QuietCandidate --> Moving: quiet test fails again
    QuietCandidate --> Stationary: candidate held for ENTER_DWELL_SEC (1.0s)
    Stationary --> NotQuietCandidate: quiet test fails
    NotQuietCandidate --> Stationary: quiet test passes again
    NotQuietCandidate --> Moving: candidate held for EXIT_DWELL_SEC (0.0s = instant)
```

**Asymmetric dwell, by design**: a false "still stationary" reading during the first samples of
real motion is the dangerous direction — it would let bias tracking (or the large deadband) keep
running against contaminated data. A false "not stationary" during a real stationary window only
costs a slightly later bias update or a few extra samples using the small deadband. So: commit to
`stationary=True` only after a full second of sustained quiet, but drop back to `False` on the
very first sample that fails the test.

## 8. Tilt tracking — a separate mechanism

`drivers/tilt.py::TiltTracker` runs on the same accelerometer stream but answers a completely
different question — "what orientation is the chassis in" (upright / tilted / on its back / on a
side / inverted), not "is it moving." Its committed state is **report-only**: nothing may gate
motion on tip state. The one motion gate is the tilt safety stop (`TiltStopGate`, `TILT_STOP_*`,
2026-11-05), which reads robosense's `fast_tilt_deg` (a second 0.1 s EMA in the same tracker,
`imu.tilt.fast_tau_sec`, no dwell; ImuSample schema 4), not the 0.5 s `tilt_deg`. Don't conflate it with `StationaryGate` just
because both are accelerometer-derived and both use a dt-aware EMA + hysteresis + dwell shape —
they answer unrelated questions and neither consumes the other's output.

Briefly: raw accel is rotated into the chassis (forward/left/up) frame, corrected for a small real
mounting offset (`IMU_TILT_UPRIGHT_REF_RAW`), filtered (`IMU_TILT_FILTER_TAU_SEC = 0.5s`, rejects
track/motor vibration), and classified by the angle between the filtered gravity vector and
chassis-up. A gravity-magnitude gate (`IMU_TILT_GRAVITY_TOL_G`) holds the last committed state
during real linear acceleration (braking, a full-PWM launch, an impact) rather than misclassifying
it, only giving up to `unknown` after a sustained rejection. Thresholds here
(`IMU_TILT_UPRIGHT_MAX_DEG = 5.0`, `IMU_TILT_TIPPED_MIN_DEG = 46.0`) were pinned against a real
2026-07-30 tip-over event, not guessed — see the file's own docstring for the measured table.

## 9. The DMP alternate path (disabled)

The ICM-20948 has an onboard DMP (Digital Motion Processor) that can do its own 6-axis
gyro+accel sensor fusion (a "Game Rotation Vector") entirely in silicon, producing an absolute
orientation quaternion instead of a raw rate to integrate. `drivers/icm20948_dmp_reader.py` mirrors
`ICM20948Reader`'s interface (same `latest()`/`pop_heading_delta_deg()`/`reset_heading()` surface)
so `SensorHub` can swap between the raw and DMP readers behind `IMU_USE_DMP` without the rest of
the codebase caring which is running. Heading semantics differ on purpose: the raw path integrates
rate×dt every sample; the DMP path already has an absolute yaw each packet, so it tracks *deltas
between packets* instead. It has its own CW/CCW scale pair (`IMU_DMP_YAW_SCALE_CW/CCW`) and its own
settle window (`IMU_DMP_SETTLE_SEC`, a known-optimistic 10s placeholder — a real stationary soak
measured the actual convergence transient at 60–90s).

**`IMU_USE_DMP = False`**, turned off 2026-08-05 after ground-truth hardware testing: CW sensor
ratio scattered inconsistently across reps (1–5% correction, unlike the raw path's steady sub-1%),
and CCW repeatably lost ~25–30% of a confirmed-true 1080° spin with **zero logged DMP/I2C errors**
— a magnitude no sensitivity tolerance explains. Leading suspicion is silent FIFO overflow dropping
samples during a sustained high-load spin; root cause was never confirmed. Do not re-enable without
first instrumenting `ICM20948DMP.stats`' packet-health counters (currently only surfaced in
`tools/spin_calibrate.py`, not production `robotmain.py`) — see `Documentation/TODO.md`'s heading section for
this as still-open work.

## 10. Consumers — where heading actually goes

**The map/navigation path**: `mapping/motion_estimator.py::MotionEstimator` runs its own
background thread polling `SensorHub`, accumulating *both* cumulative IMU heading and cumulative
encoder heading independently (`_cum_imu_heading_deg`, `_cum_encoder_heading_deg`). Multiple
downstream consumers (mapping, telemetry) each drain their own delta since their *own* last call
via `consume_motion_delta(consumer=...)`, a per-consumer cursor pattern that prevents two
simultaneous readers from double-counting or racing each other over the same underlying
accumulator. Whether a given delta actually uses the IMU or falls back to
`estimate_encoder_heading_delta_deg` (derived from differential wheel travel) is a **freshness
switch**, not a blend: `IMU_USE_FOR_DEAD_RECKONING` and whether the latest IMU sample is younger
than `IMU_MAX_SAMPLE_AGE_SEC` (0.50s) decide it outright, every time. There is no probabilistic
fusion of the two happening here.

**⚠️ The spin-primitive nuance that caused real confusion this session**: `robo spin`
(`navigation/runtime.py::run_primitive_spin`) does **not** use any of the above in real time to
decide when to stop. This robot has an encoder, so
`use_imu_spin_correction = SPIN_CLOSED_LOOP_ENABLE and imuReader is not None and encoderTracker is None`
evaluates `False` — the entire IMU-feedback closed-loop spin-correction path
(`SPIN_CLOSED_LOOP_*` constants) is skipped, logged as `"primitive spin: encoder-guided mode,
skipping IMU correction loop"`. The chassis physically stops based purely on encoder ticks against
`SPIN_ENCODER_INCHES_PER_DEG_CW/CCW` — a completely separate calibration from everything in this
document. Meanwhile, the background gyro integration described above keeps running the entire
time, unaffected by and uninvolved in that stop decision, and it's *that* accumulator's value which
eventually reaches the map via `MotionEstimator`. In other words: **the encoder decides where the
chassis actually stops; the gyro decides what the software continuously believes about heading in
between and after spins.** Two independently-calibrated numbers, two different jobs, easy to
conflate:

| | Governs | Calibrated via | Constant |
|---|---|---|---|
| Encoder | Physical spin termination point | Ground-truth 360° spins, encoder ticks | `SPIN_ENCODER_INCHES_PER_DEG_CW/CCW` |
| Gyro | Continuous background heading belief | Ground-truth 360° spins, IMU integration | `IMU_YAW_SCALE_CW/CCW` |

**Long-run drift correction**: pure gyro dead-reckoning drifts over time no matter how well tuned
— the stationary-gated deadband (§6) bounds the *while genuinely still* case specifically, it does
not make the sensor perfect while moving. The system's actual answer to unbounded drift is periodic
AprilTag-based relocalization, which resets accumulated pose error against ground truth: `robo
relocalize` and the look-first step of explore and goto square up on a known tag, and passive tag fixes
(`TAG_PASSIVE_FIX_ENABLE`, mapping/tag_passive_fix.py) do the same whenever the robot stops with one
close and near dead ahead. Note: `mapping/ekf_localizer.py` exists in this codebase but, per the
2026-09-20 audit, is **not** the live pose estimator — don't assume "EKF" is doing probabilistic
sensor fusion here just because the file exists; the live mechanism is the freshness-switch
odometry described above plus discrete tag corrections.

## 11. Config reference

All constants live in `config.py`. "Poll-rate-coupled" flags anything whose correct value depends
on `IMU_POLL_HZ` (or on the noise floor a change to it would shift) and should be re-validated
after any future rate change.

| Constant | Current value | Meaning | Poll-rate-coupled? |
|---|---|---|---|
| `IMU_ENABLE` | `True` | Master enable for the IMU subsystem | No |
| `IMU_POLL_HZ` | `225.0` | Sample rate (poll or, if interrupt-driven, the sensor's configured ODR) | — (this *is* the rate) |
| `IMU_IDLE_SLEEP_SEC` | `0.002` | Poll-loop backoff when no sample is ready | No |
| `IMU_GYRO_LSB_PER_DPS` | `131.0` | Raw gyro counts per deg/sec at the configured FSR | No (fixed by FSR config) |
| `IMU_HEADING_SIGN` | `1.0` | Sign convention: `+1` = CCW-positive (math convention) | No |
| `IMU_INT_ENABLE` | `True` | Interrupt-driven sampling instead of fixed-period polling | No |
| `IMU_INT_GPIO_CHIP` / `_LINE` / `_CONSUMER` | `/dev/gpiochip0` / `7` / `robot1-imu-int` | GPIO wiring for the data-ready interrupt | No |
| `IMU_INT_WAIT_TIMEOUT_SEC` | `0.1` | Max wait per interrupt edge before re-checking shutdown | No |
| `IMU_USE_DMP` | `False` | Use the onboard DMP fusion instead of raw gyro integration | No |
| `IMU_DMP_POLL_HZ` | `50.0` | Cap on the DMP reader's poll loop (DMP itself free-runs ~55Hz) | No |
| `IMU_DMP_YAW_SCALE_CW` / `_CCW` | `1.030` / `1.067` | DMP-path equivalent of §5's scale constants | Yes, if DMP is ever re-enabled |
| `IMU_DMP_SETTLE_SEC` | `10.0` | Withhold DMP heading/tilt this long after init (known-optimistic; real transient is 60-90s) | No |
| `IMU_YAW_SCALE_CW` | `1.0043` | Raw-path CW rate scale correction | **Yes** |
| `IMU_YAW_SCALE_CCW` | `1.0042` | Raw-path CCW rate scale correction | **Yes** |
| `IMU_BIAS_SAMPLES` | `2250` | Startup bias-averaging window (≈10s at 225Hz) | Yes (expressed in samples, not seconds) |
| `IMU_GYRO_DEADBAND_DPS` | `0.08` | Base per-sample deadband, always active unless stationary-gated one applies | Weakly (noise floor shifts with rate) |
| `IMU_STATIONARY_DEADBAND_DPS` | `7.0` | Larger per-sample deadband, active only once `StationaryGate` confirms stillness | **Yes** |
| `IMU_MAX_SAMPLE_AGE_SEC` | `0.50` | Staleness cutoff for trusting the IMU over encoder in odometry fusion | No |
| `IMU_USE_FOR_DEAD_RECKONING` | `True` | Master switch for the freshness-based IMU/encoder odometry choice | No |
| `IMU_ACCEL_LSB_PER_G` | `16384.0` | Raw accel counts per g at ±2g FSR | No |
| `IMU_TILT_ENABLE` | `True` | Master enable for tip-over/orientation tracking | No |
| `IMU_ACCEL_AXIS_FORWARD` / `_LEFT` / `_UP` | `(0,1.0)` / `(1,1.0)` / `(2,1.0)` | Raw-axis-to-chassis-frame mapping, hardware-confirmed | No |
| `IMU_TILT_UPRIGHT_REF_RAW` | `(800.0, -600.0, 16270.0)` | Measured upright reference vector (mounting isn't perfectly level) | No |
| `IMU_TILT_FILTER_TAU_SEC` | `0.5` | dt-aware EMA time constant for tilt filtering | No |
| `IMU_TILT_GRAVITY_TOL_G` | `0.25` | Classify only when filtered `|a|` is within this of 1g | No |
| `IMU_TILT_UPRIGHT_MAX_DEG` | `5.0` | ≤ this = upright | No |
| `IMU_TILT_TIPPED_MIN_DEG` | `46.0` | ≥ this names a face; below is `tilted` (reported, unnamed) | No |
| `IMU_TILT_HYSTERESIS_DEG` | `2.0` | Sticky upright/inverted boundary widening | No |
| `IMU_TILT_INVERTED_MIN_DEG` | `145.0` | ≥ this = inverted | No |
| `IMU_TILT_DWELL_SEC` | `0.75` | Candidate hold time before a tilt-state transition commits | No |
| `IMU_TILT_UNKNOWN_AFTER_SEC` | `3.0` | Sustained gravity-gate rejection before reporting `unknown` | No |
| `IMU_STATIONARY_ENABLE` | `True` | Master enable for the stationary gate + bias tracking + gated deadband | No |
| `IMU_STATIONARY_GYRO_STD_DPS` | `2.5` | Windowed gyro-rate std threshold for "quiet" | **Yes** (noise floor) |
| `IMU_STATIONARY_ACCEL_STD_G` | `0.02` | Windowed accel-norm std threshold for "quiet" | Weakly; validated against 3 real nudges but never independently exercised (§13) |
| `IMU_STATIONARY_VARIANCE_TAU_SEC` | `0.3` | dt-aware EMA window for both variance estimates | No |
| `IMU_STATIONARY_ENTER_DWELL_SEC` | `1.0` | Sustained-quiet time required to commit `stationary=True` | No |
| `IMU_STATIONARY_EXIT_DWELL_SEC` | `0.0` | Time required to commit `stationary=False` (instant) | No |
| `IMU_STATIONARY_BIAS_TAU_SEC` | `30.0` | EMA time constant for the continuous post-convergence bias nudge | No |
| `IMU_STATIONARY_BIAS_MAX_RATE_DPS_PER_SEC` | `0.01` | Hard cap on how fast the nudge can move the bias | No |
| `IMU_STATIONARY_RECAL_MOTION_SEC` | `120.0` | Accumulated motion-time before `bias_needs_recal` | No |
| `IMU_STATIONARY_RECAL_MAX_AGE_SEC` | `600.0` | Wall-clock backstop for `bias_needs_recal` | No |
| `IMU_STATIONARY_RECAL_HOLD_SEC` | `3.0` | Extra forced-stationary hold once wiring B sees staleness | No |
| `IMU_STATIONARY_ACTIVE_RECAL_ENABLE` | `True` | Enables wiring B's active drive-pause-to-recalibrate behavior | No |

## 12. Calibration & diagnostic playbook

**Check for stationary drift** — `tools/imu_drift_test.py` (robot must be genuinely still, run
with `robot.service` stopped):
```
systemctl --user stop robot.service
cd ~/robot/src/robosrc
~/robot/robotenv/bin/python tools/imu_drift_test.py --duration 60
systemctl --user start robot.service
```
It logs `gz_raw`, `bias_raw`, `gz_dps`, accumulated `heading`, a running `drift/min`, and per-second
`gstd`/`astd` (the same two numbers `StationaryGate` compares against threshold) with a `stat=Y/N`
flag. At the end it prints a verdict: `GOOD` (< 1 deg/min), `MARGINAL` (1–5 deg/min — "EKF will
need frequent tag corrections"), or worse. Re-run this after touching `IMU_POLL_HZ`,
`IMU_GYRO_DEADBAND_DPS`, `IMU_STATIONARY_DEADBAND_DPS`, or either `IMU_STATIONARY_*` threshold.

**Re-calibrate `IMU_YAW_SCALE_CW/CCW`** — ground truth, not the robot's own reported number:
1. Mark or note the robot's true physical heading.
2. Command N repeated 360° spins in one direction (10 is a good number — it turns a ~1° per-spin
   error into a much easier-to-measure ~10° cumulative one).
3. Physically compare the final heading to the true start — not `robo get-status`'s belief, the
   real world.
4. `new_scale = old_scale * (360 * N) / (measured_total_degrees)`.
5. Repeat for the other direction. **Do not assume the two constants are swapped or not-swapped**
   — if there's any doubt about which named constant governs which physical direction, verify with
   a deliberately wrong pair of values first (see §5's 0.900/1.100 example) before committing a
   small real correction to the wrong one.
6. Redo the whole thing after any `IMU_POLL_HZ` change, any `IMU_GYRO_DEADBAND_DPS`/
   `IMU_STATIONARY_DEADBAND_DPS` change, or a sensor/board swap.

## 13. Known limitations / open items

Open heading work (DMP retry, host-fusion comparator, external corrections) is tracked in `Documentation/TODO.md`.

- **`IMU_STATIONARY_ACCEL_STD_G` (0.02) is validated but not proven optimal**: three real
  hand-applied nudges during 2026-09-24 testing all measured `astd` peaking at 0.015 — close to,
  but never crossing, the 0.02 threshold — while `gstd` caught every one of them decisively (10–30x
  over its own threshold). The gate correctly classified all three as "not stationary" because it
  only needs *one* signal to fail the quiet test, so this isn't a known bug — but it does mean the
  accel threshold's own correctness has never been independently exercised. A genuinely
  translation-only disturbance (no rotation at all) would be needed to test it in isolation, and
  that's hard to produce by hand on a wheeled robot — every nudge tried so far coupled in enough
  rotation for the gyro to dominate.
- **`IMU_INT_ENABLE`'s comment/value mismatch** (§2): worth a quick confirmation, not urgent.
