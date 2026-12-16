# Timebase — a shared, queryable time reference for cross-process sensor fusion

**Measurement qualification (audit, 2026-09-20):** the historical onset experiment below
measured repeatable ~17ms offsets and scatter close to a 30fps quantization floor. That does
not establish an absolute camera/IMU offset or a hard upper bound on underlying jitter:
frame phase and detection thresholds also affect onset timing. Preserve the original data;
obtain a higher-resolution reference before applying a global offset or making an RT-kernel
case. Validate sensor jitter under realistic load.

**Status (2026-09-08): Steps 0-3 are BUILT, MERGED, and hardware-validated on robot1; Step 4's
measurement harness ran and produced its one trustworthy number (a ~17ms systematic camera-IMU
bias, reproducible across two cameras). This plan's build-and-instrument scope is CLOSED — see
§10 for the full status and what's deliberately left unresolved (the jitter number, pending a real
VIO consumer to derive a tolerance from). `Documentation/RT_KERNEL_PLAN.md` remains deferred, unchanged by this
closure.**

Handoff document for another agent or session. Read `AGENTS.md` first (process-isolation
architecture, I²C/sensor sections), then `Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md` §13 (the localization roadmap
this unblocks), then this file. `Documentation/RT_KERNEL_PLAN.md` is a separate, deferred escalation path — read
its §9 status note before considering it.

Planned 2026-08-24/25, after a design discussion about visual-inertial odometry (VIO). Not itself a
VIO plan — this is the prerequisite VIO is blocked on, scoped as standalone, **sequentially**
testable infrastructure.

---

## 1. What this is, and what it deliberately is not

**Timebase is a small, queryable time-indexed history of the robot's IMU heading integral,
published cross-process, plus an accurate per-frame camera capture timestamp — built on top of an
IMU sampling path that is event-driven rather than polled.** That's the whole scope. It answers
one question — *"what did the IMU say at time T, where T is a moment in the recent past"* — for
any process that needs it, as accurately as this hardware allows without new sync hardware.

**It is NOT:**
- Not VIO. It does not fuse camera and IMU data, estimate pose, or touch the map.
- Not a change to any live behavior, pose-correction path, or safety gate.
- Not a new transport mechanism for the cross-process history — it reuses `procs/shm_slot.py`'s
  existing seqlock pattern unchanged, just with a different payload shape.
- Not the PREEMPT_RT kernel work. That is `Documentation/RT_KERNEL_PLAN.md`, deliberately separate, and is the
  escalation path only if everything in this document, fully built and measured, still falls short
  of the accuracy VIO needs (see §9).
- Not camera/IMU hardware-triggered sync (FSYNC/STROBE). Investigated and set aside for now — see
  the design-discussion history; the OV5647's FREX/STROBE mode is mutually exclusive with the
  sensor's normal continuous-streaming mode this robot's whole vision pipeline depends on, so it
  doesn't fit the "always-on" use case this plan targets. May be worth revisiting later for a
  narrower, deliberately-triggered use (e.g., single synced frames bookending a spin), but that is
  out of scope here.

---

## 2. Why this is needed — three gaps, found by reading the actual code

### Gap A — camera frames carry no real capture timestamp today
`vision/pipeline.py::capture_bundle()` returns an `ImageBundle` (`raw`, `bgr`, `rgb`, `gray`) with
**no timestamp field**. The only timestamp that reaches a consumer is `publish_ts = monotonic()`
in `vision/vision_proc.py:321`, taken **after every detector for the current mode has run and the
frame has been JPEG-encoded** — for face-detection mode that is up to ~650ms after the real
exposure (AGENTS.md: dlib HOG mean 643ms, worst 2262ms).

### Gap B — the IMU's own sample timing is polled, not event-driven
`drivers/sensor_hub.py`'s IMU thread re-checks every ~2ms until data looks ready, tracking the
sensor's own output rate — adaptive, but still "ask repeatedly," not "get woken the instant a
sample lands." A plausible, never-diagnosed contributor to AGENTS.md's open residual: the IMU
thread's rate drops from ~98Hz idle to ~62Hz under motion, cause never found. **Confirmed fixable
without new wiring**: the ICM20948's `INT` (data-ready interrupt) pin is already routed to GPIO7
(physical pin 26 / CE1) on this robot's SparkFun Auto pHAT — checked by the operator against the
physical board — and that pin is documented "unused" in this repo's own GPIO pin table. No new
hardware, no soldering.

### Gap C — no cross-process way to ask "what was the heading at time T"
`mapping/motion_estimator.py::MotionEstimator` already integrates IMU heading continuously at the
sensor's native rate inside the i2c child (`heading_deg_total` free-runs; AGENTS.md). That math is
sound and needs no rearchitecture. But it lives in the **parent process** with a private poll
thread the vision process can't reach, and its API is delta-since-last-call, not "value as of an
arbitrary past timestamp" — which is what a camera frame's (already-past) capture time needs.

### Why this is not a clock-sync problem
Both processes run on one Pi 4 under one kernel `CLOCK_MONOTONIC`. Every `monotonic()` call in
every process is already directly comparable — no drift, no distributed-clock problem. Fixing
Gaps A, B, and C is sufficient; nothing more elaborate is needed on this hardware for the "always-
on" use case this plan targets.

---

## 3. Order of operations — built and measured as a sequence, not all at once

**Each step is built, deployed, and measured on its own before the next begins.** This is
deliberate: it's the only way to attribute a measured improvement (or regression) to a specific
change, matching this codebase's established practice of isolated A/B measurement (the wake-word
canary test, the audio on/off comparison table) rather than bundling changes and guessing which one
mattered. A step that doesn't show its expected improvement is a signal to stop and re-examine, not
to keep stacking changes on top of an unexplained result.

**CPU isolation goes first, since every later step's before/after numbers should be taken with it
already in place** — otherwise a later step's contribution gets contaminated by whether isolation
itself was helping. Doing it first means paying that re-measurement cost once instead of for every
prior step.

### Step 0 — CPU isolation (kernel boot parameters)
**Prerequisite for everything below. Build and validate this alone first; do not proceed to
Step 1 until this is confirmed stable. This step requires operator action — see §4.**

Boot-parameter change, not a kernel swap (that's `Documentation/RT_KERNEL_PLAN.md`, separate and deferred):
`isolcpus=`, `nohz_full=`, `rcu_nocbs=` in `/boot/cmdline.txt` (or `/boot/firmware/cmdline.txt` on
newer layouts), isolating **exactly core 3** — the same core already reserved for the sensor
process via `PROC_SENSOR_CPUS = (3,)` (`config.py:609`), not a new allocation. Isolating more than
one core on a 4-core Pi 4 risks starving normal init/systemd/SSH; this is a scoped, minimal
change, not "isolate everything."

**Validation before moving to Step 1:** confirm the robot boots normally, `robot.service` starts
cleanly (watch logs ≥20s per this repo's standard post-restart discipline), and re-run the
existing `[TELEMETRY][i2c]` idle/under-motion rate measurement to get a **new baseline** — this
baseline, not the pre-isolation one, is what every subsequent step gets compared against.

> **✅ DONE 2026-08-25 — applied, validated, and the result is a real negative finding worth
> knowing before Step 1.** Operator applied `isolcpus=3 nohz_full=3 rcu_nocbs=3` to
> `/boot/firmware/cmdline.txt` on robot1 (backed up first to `cmdline.txt.bak`), rebooted, SSH and
> `robot.service` came back clean (20s+ log watch, zero tracebacks).
>
> **`nohz_full` and `rcu_nocbs` are INERT on this kernel.** `dmesg` on reboot: `Housekeeping: nohz
> unsupported. Build with CONFIG_NO_HZ_FULL` — both params logged as unknown, passed through to
> userspace untouched. Stock Raspberry Pi OS's kernel (`6.1.0-rpi8-rpi-v8`) isn't built with
> `CONFIG_NO_HZ_FULL`. Only `isolcpus=3` is real — confirmed via
> `/sys/devices/system/cpu/isolated` reading `3`. The two dead params were left in `cmdline.txt`
> rather than reverted (harmless, and a future `Documentation/RT_KERNEL_PLAN.md` kernel build would make them
> live for free) — flag this if anyone goes looking for why `nohz_full` "didn't do anything."
>
> **`isolcpus=3` alone measured statistically indistinguishable from the pre-Step-0 baseline
> already in `AGENTS.md`, both idle and under real motion.** Idle (185s, 92 windows): IMU 99.3 Hz
> mean (worst gap 26.4 ms, 25/92 windows w/ late samples), encoder 49.8 Hz (worst 23.7 ms, 0
> late), proximity 20.0 Hz (worst 52.1 ms), 8×8 5.0 Hz — versus AGENTS.md's pre-existing idle
> numbers (IMU 98.1 Hz worst 26.8 ms, encoder 49.5 Hz worst 26.3 ms, proximity 19.9 Hz worst
> 54.1 ms). Under motion (`robo scan`, 150s, drive=1 windows only, n=27): IMU 98.9 Hz mean (worst
> gap 28.1 ms), encoder 49.6 Hz (worst 22.3 ms), proximity 19.9 Hz (worst 52.7 ms) — versus the
> post-process-isolation motion numbers already in `AGENTS.md` (IMU worst 26.8 ms, encoder worst
> 23.1 ms, proximity worst 52.9 ms). **No measurable win from isolcpus alone.** Plausible reading:
> the sensor process's `SCHED_FIFO` + `sched_setaffinity` pinning (`procs/sched.py`) was already
> keeping other work off core 3, so formal scheduler isolation had nothing left to buy — `isolcpus`
> mainly matters when something *else* keeps landing on that core, which this setup already
> prevented by other means. **This is the honest new baseline** (numbers above), not an improved
> one — Step 1 gets compared against it, not against a hoped-for gain.
>
> **One unrelated, real, one-off bug surfaced during the motion capture, not investigated (out of
> this plan's scope):** `[ERROR][sensors] i2c rate log error: 'NoneType' object has no attribute
> 'get'` fired once at 15:11:21 during the `robo scan` run, did not repeat, and did not visibly
> break telemetry (the next window's `[TELEMETRY][sensors] i2c` line published normally). Likely a
> transient race in the rate-stats window reset/swap. Also observed during the same run: a normal
> `spin-bind → CORNER ESCAPE → success` sequence — expected roam-loop behavior, not a defect.

### Step 1 — IMU INT-pin event-driven sampling (Gap B)
**Builds directly on Step 0's isolated core.** Three pieces:
1. **ICM20948 register configuration** — currently zero code in `drivers/ICM20948.py` touches
   interrupt registers at all (checked, not assumed). Enable the raw-data-ready interrupt
   (`RAW_DATA_0_RDY_EN`, Bank 0) and configure `INT` for a short pulse rather than latched output.
2. **Kernel-timestamped edge detection.** Not every GPIO Python path gives a genuinely
   kernel-sourced timestamp — this is the detail that makes the whole step worth doing. Use the
   **`gpiod` v2 character-device API**, whose `LineEvent` carries a `timestamp_ns` captured by the
   kernel driver at the actual interrupt instant, not by whenever a Python thread got scheduled to
   notice. This is a small, separate dependency from `gpiozero` (which stays exactly as-is for
   motor control) — used only for this one precise-timing purpose.
3. **Wire into the existing i2c child thread**, replacing the current adaptive-poll wait with an
   edge-triggered wake: the interrupt both times and triggers the immediately-following I²C read
   of the actual sample register. Same process, same `SCHED_FIFO` priority, same CPU pinning —
   only the wake condition changes.

**Validation before moving to Step 2:** re-run `[TELEMETRY][i2c]` idle and under-motion, compare
against Step 0's baseline specifically. **This is the step that should show whether the
"~62Hz-under-motion" residual (AGENTS.md, never explained) was a polling-granularity artifact.**
If it isn't, that's a real, useful negative result — don't paper over it by moving on before
understanding why.

> **✅ DONE AND HARDWARE-VALIDATED 2026-08-25.** `IMU_INT_ENABLE = True` in `config.py`, running
> live on robot1. Getting here surfaced three real, unrelated problems, each found by measurement
> and fixed in turn — read all three before touching this path again, especially if it's ever
> disabled and re-enabled after other changes.
>
> - **Piece 1 (registers):** `drivers/qwiic_icm20948.py::enableRawDataReadyInterrupt()` — clears
>   `INT_PIN_CFG` bit 5 (pulse, not latch) and sets `INT_ENABLE_1` bit 0 (`RAW_DATA_0_RDY_EN`),
>   read-modify-write so unrelated bits (e.g. `BYPASS_EN`) survive. Register-level tested against a
>   fake I2C driver (`test/test_qwiic_icm20948_int.py`) — real bit values, no hardware.
> - **Piece 2 (edge detection):** new `drivers/gpio_int.py::GpioEdgeWaiter`, confirmed against the
>   REAL `gpiod` 2.x API (installed and introspected in a throwaway venv, not guessed from memory
>   — `request_lines`, `LineSettings`, `wait_edge_events(timeout) -> bool`,
>   `read_edge_events() -> list[EdgeEvent]`, `EdgeEvent.timestamp_ns`). `event_clock=Clock.MONOTONIC`
>   is the library default and is set explicitly anyway. Dependency-free at import time (`gpiod` is
>   only imported inside `.open()`), so the module itself needs no hardware to unit-test
>   (`test/test_gpio_int.py`, fakes the line-request object).
> - **Piece 3 (wiring):** `drivers/ICM20948.py::ICM20948Reader` gained `_run_interrupt_driven()`
>   (used automatically when constructed with an `int_waiter`; `_run()` otherwise unchanged) and
>   `poll_once(ts_override=...)`, which lets a sample's `ts` come from the kernel edge timestamp
>   instead of a post-read `monotonic()` — dt and the heading integral become edge-to-edge, not
>   read-to-read. `drivers/sensor_imu.py::ICM20948Driver._build_int_waiter` enables the interrupt
>   and opens the waiter, catching every failure mode (missing `gpiod`, register write failure, line
>   already claimed) and returning `None` rather than raising, so a hardware/dependency problem
>   degrades to the existing polling reader instead of breaking sensor bring-up. Threaded end to end
>   through `SensorHub`/`create_default`/`robotmain.py`'s `hub_kwargs` from five new `IMU_INT_*`
>   config constants. Unit-tested with fakes end to end
>   (`test/test_imu_int_reader.py`, `test/test_sensor_imu_int.py`) — 28 new tests, 349 total pass,
>   ruff clean, pyright clean (`self._int_waiter` is duck-typed `Optional[Any]` rather than
>   `GpioEdgeWaiter` on purpose, so tests can inject a fake with no `gpiod` import at all).
>
> **Real finding, resolved 2026-08-25:** robot1's venv (`--system-site-packages`) inherited a
> stray system-wide `gpiod` **1.6.3** (`python3-libgpiod:arm64`, apt-installed as an unused
> transitive dep — `apt-cache rdepends` empty, and the only thing that references `gpiod` at all,
> `adafruit_blinka`, resolves to its dedicated `RASPBERRY_PI_4B` backend on this hardware, never
> the gpiod-based generic-Linux one). That is the OLD v1 API, incompatible with the code above.
>
> Before upgrading: backed up the whole venv (`cp -a ~/robot/robotenv
> ~/robot/robotenv.bak-20260825`, 871M, confirmed matching size). Then `pip install gpiod` inside
> the venv pulled a **prebuilt aarch64 wheel (2.5.0, manylinux2014/2.17/2.28) — no compilation
> needed**. Confirmed after install: the venv's Python sees 2.5.0 with the exact API surface
> `drivers/gpio_int.py` was written against (`request_lines`, `LineSettings`, `Edge`/`Bias`/`Clock`
> enums, `EdgeEvent.timestamp_ns`); the system-wide `/usr/bin/python3.11` outside the venv still
> sees 1.6.3, untouched; Blinka (`import board`) still resolves fine; all 349 unit tests still
> pass. `requirements.txt` updated (`gpiod>=2.0`, with a note distinguishing it from the apt
> package). Restore path if ever needed: `mv ~/robot/robotenv ~/robot/robotenv.broken && mv
> ~/robot/robotenv.bak-20260825 ~/robot/robotenv` + restart the service.
>
> **Problem 1 — GPIO7 was claimed by SPI0, not actually free.** `IMU_INT_GPIO_LINE=7` armed
> successfully at the register level but `GpioEdgeWaiter.open()` failed with `[Errno 16] Device or
> resource busy`. `gpioinfo` showed the kernel's SPI0 driver holding it as `SPI_CE1_N` (chip-select
> 1, an output) — `dtparam=spi=on` in `/boot/firmware/config.txt`, a stock default nothing on this
> robot actually uses (confirmed: `lsof /dev/spidev0.*` empty, no `spidev` import anywhere in the
> codebase). README's GPIO pin table calling this pin "reserved/unused" was correct about software
> usage but never accounted for the kernel-level SPI claim. **Fix:** `dtparam=spi=off` in
> `config.txt` (backed up first to `config.txt.bak-20260825`, operator-applied reboot, same
> procedure as Step 0). After reboot: `gpioinfo` shows line 7 as `SPI_CE1_N "robot1-imu-int" input
> active-high [used]` — SPI's own line name persists as a label, but the kernel driver is gone
> (`lsmod | grep spi` → nothing) and our consumer owns it cleanly.
>
> **Problem 2 — the interrupt armed, then the WHOLE i2c child went silent within seconds and had
> to be killed by the supervisor.** Proximity/distance-array command acks timed out, no sensor
> snapshot published for 30+ seconds, `[ERROR][procs/supervisor] child 'i2c' ... has not been
> doing its job for 15s -- killing it`. Immediately reverted (`IMU_INT_ENABLE = False`, restart) —
> full recovery confirmed within one restart.
>
> First hypothesis (WRONG, kept here so it isn't retried blind): that `gpiod`'s
> `wait_edge_events()` doesn't release the GIL while blocked, starving every other Python thread —
> the same failure shape AGENTS.md documents for openwakeword's TFLite call. **Tested directly with
> a standalone GIL canary** (1000Hz sleep-loop thread, same technique AGENTS.md used originally)
> running concurrently with `wait_edge_events()` on the same GPIO line: the canary stayed clean
> (worst gap 2.19ms) whether the call was active or not. **Hypothesis refuted by measurement.**
>
> **Real root cause, found by counting actual edges:** a standalone script enabled the real
> interrupt and counted edges on GPIO7 for 3 seconds — **~8000 edges/sec against an intended
> ~100Hz, an 80x flood.** Register inspection explained it: `GYRO_CONFIG_1`/`ACCEL_CONFIG_1` both
> had `FCHOICE=0` (this chip's power-on default) — with the DLPF bypassed, `GYRO_SMPLRT_DIV`/
> `ACCEL_SMPLRT_DIV` are ignored and the sensor free-runs at its native ~9kHz internal rate,
> matching the measured storm. **`RAW_DATA_0_RDY_INT` fires at whatever rate the sensor is
> ACTUALLY producing samples, independent of how often software polls it** — the pure-polling path
> never noticed because it only peeks at the latest register values whenever Python gets around to
> it; the interrupt fires on every one of those ~9000 updates/sec, flooding the shared I2C bus and
> starving every other sensor thread through legitimate bus contention, not a GIL bug.
>
> **Fix:** new `drivers/qwiic_icm20948.py::configureOutputDataRate(target_hz)`, called BEFORE
> `enableRawDataReadyInterrupt()` in `sensor_imu.py::_build_int_waiter`. Enables
> `GYRO_FCHOICE`/`ACCEL_FCHOICE` (bit 0 of the same two registers) and sets
> `GYRO_SMPLRT_DIV`/`ACCEL_SMPLRT_DIV` via this chip's `rate = 1125/(1+DIV)` ODR-generator formula,
> **deliberately leaving `GYRO_DLPFCFG`/`ACCEL_DLPFCFG` (the filter bandwidth selector, already
> preset to 7) and the full-scale-range bits untouched** — the smallest edit that makes
> `SMPLRT_DIV` take effect at all, rather than also guessing at an unverified bandwidth value from
> memory. Verified by register readback, same discipline as `enableRawDataReadyInterrupt()`'s own
> fix below (`writeByte()`'s return value is not trustworthy on this platform — see Problem 3).
> Validated with the same standalone edge-counting method, this time with `robot.service` STOPPED
> to avoid a second-process bus race (see Problem 3): **102.5 Hz measured against a 100Hz target,
> clean periodic spacing (worst inter-edge gap 9.8ms), sane accel/gyro values.**
>
> **This is a real, deliberate behaviour change, not just a rate change:** the gyro/accel DLPF is
> now genuinely in the signal path, where it was fully bypassed before. Operator-confirmed on
> Grafana: the raw feed visibly smoothed. A follow-up 360° spin measured accurate. Checked what
> else in the signal chain might now be redundant: nothing else needed to change — gyro bias
> subtraction and the deadband address DC-ish residual offset (not what the DLPF touches), yaw
> scale is a sensitivity calibration, and the tilt detector's own EMA (`IMU_TILT_FILTER_TAU_SEC`)
> targets motor vibration rejection and is calibrated against real recorded fall data; none of
> those get a principled retune from this change alone, and `TIMEBASE_PLAN.md`'s own scope
> boundary already rules out touching pose-correction constants here regardless.
>
> **Problem 3 — a smaller, procedural lesson, not a code bug:** diagnosing Problem 2 with a
> standalone script that opened a SECOND connection to the same physical IMU while `robot.service`
> was still running gave inconsistent, contradictory register-readback results between runs. Root
> cause: `drivers/i2c_mutex.py`'s bus serialization is a process-global monkeypatch — it protects
> nothing across a process boundary — so the diagnostic script's bank-select writes and
> `robot.service`'s own concurrent IMU polling (which also flips banks every read) raced on the
> chip's real, physical, stateful `REG_BANK_SEL` register. This is exactly the AGENTS.md rule 7
> scenario ("never run ad-hoc test processes in parallel with robot.service") and is why the fix
> was re-verified with the service stopped rather than trusted from the contended run. Also: the
> earlier `enableRawDataReadyInterrupt()` fix (bit-manipulation write, done in the same session)
> uncovered that `writeByte()`'s return value is **not** a reliable success signal on this
> platform — the `linux_i2c` backend returns `smbus2.write_byte_data()`'s result, which is `None`
> on success (failure is a raised `IOError`, not a falsy return); trusting `bool(writeByte(...))`
> made that method report failure on every real write that had actually succeeded. Both
> `enableRawDataReadyInterrupt()` and `configureOutputDataRate()` verify success via register
> readback instead, and the unit tests were rewritten so the fake I2C driver returns `None` on
> write too, so this exact class of bug can't hide again.
>
> **Final validated numbers, `[TELEMETRY][i2c]`, same methodology as Step 0 (idle 185s / `robo
> scan` motion 150s, drive=1 windows only), compared against Step 0's baseline:**
>
> | | Step 0 idle | Step 1 idle | Step 0 motion | Step 1 motion |
> |---|---|---|---|---|
> | IMU mean Hz | 99.3 | **101.9** | 98.9 | **101.8** |
> | IMU worst gap | 26.4 ms | **20.0 ms** | 28.1 ms | **21.3 ms** |
> | IMU late-sample windows | 25/92 (27%) | **1/93 (1%)** | 7/27 (26%) | **4/58 (7%)** |
> | encoder / proximity / 8×8 | — | unchanged | — | unchanged |
>
> **A real, measurable win** (worst gap −24% both idle and motion; late windows down an order of
> magnitude), zero errors over both windows, zero escape/bind escalation during the motion run
> (two isolated single spin-binds, well under the 5-streak threshold — ordinary roam behaviour).
> This does **not** independently re-confirm or refute AGENTS.md's older, pre-process-isolation
> "~62Hz-under-motion" residual — that number predates Step 0's own migration-era baseline, which
> already showed under-motion IMU holding ~99Hz, so whatever caused the historical 62Hz figure was
> already resolved before this step; Step 1's motion numbers here are a continuation of that
> healthy baseline, not a new answer to the old question.

> **⚠️ ADDENDUM 2026-08-25/26, after Step 3: `IMU_POLL_HZ` raised 100 → 225Hz for VIO headroom —
> LIVE, BUT STILL OPEN.** First attempt validated at idle only (a process mistake), regressed
> under real `robo scan` motion, and was reverted; root-caused, fixed, and re-attempted the same
> day, with a next-day follow-up cutting a second real contributor (servo bus traffic). **The rate
> is live at 225.0 and the specific failures that blocked it (`did not ack`/`proximity_stale`) are
> fixed, but the IMU still does not hold a steady rate** — idle settles ~205-220Hz (a few % under
> target) and motion has measured as low as 139-172Hz. Full incident writeup and the still-open
> next steps are in `AGENTS.md`'s IMU section (search "ROOT-CAUSED, FIXED, and RE-ATTEMPTED" and
> "STILL OPEN"); short form:
> - 225 chosen over 200 because it's an exact match to this chip's `1125/(1+DIV)` ODR generator
>   (`DIV=4`); 200's closest achievable rate is 187.5Hz. `IMU_BIAS_SAMPLES` scaled to match
>   (1000→2250) to hold the ~10s settle time constant.
> - **First attempt: validated at idle only, regressed under motion.** Idle looked clean, but under
>   a real `robo scan` motion test: encoder gaps to 123ms, proximity read duration spiked to
>   1049ms once, and the forward safety gate correctly fired `stopped_for_safety
>   reason=proximity_stale age_sec=1.28`. Fail-closed worked; the underlying degradation was real.
>   Reverted to `IMU_POLL_HZ=100.0`/`IMU_BIAS_SAMPLES=1000`, re-validated clean.
> - **The initial "bus bandwidth ceiling" hypothesis was wrong.** A later software-only fix (the
>   8×8 check-rate floor, `VL53L5CX_CHECK_HZ_FLOOR`) measurably helped at a re-attempted 187.5Hz
>   without touching bandwidth — inconsistent with a hard ceiling. New command-thread
>   instrumentation (`cmd(...)` on `[TELEMETRY][i2c]`) found the real mechanism: the i2c child's
>   command thread is deliberately the LOWEST-priority SCHED_FIFO thread on its core, and the
>   shared bus lock (`drivers/i2c_mutex.py`, previously a plain `threading.RLock`) had no fairness
>   guarantee — a higher IMU rate let the higher-priority sensor threads win the lock race against
>   it for hundreds of consecutive rounds, occasionally taking `refresh_proximity_now` execution to
>   482ms, 17ms short of the 500ms parent ack timeout, and directly causing a `proximity_stale`
>   safety stop.
> - **Fixed with `_FairLock`**, a reentrant, FIFO-ticket-ordered lock replacing the RLock — a
>   thread already queued can no longer be starved by a faster, later-arriving one. 7 unit tests
>   (`test/test_i2c_fair_lock.py`).
> - **Re-validated under real `robo scan` motion, both rates:** 187.5Hz clean over 70s (zero
>   `did not ack`, zero `proximity_stale`, `cmd()` execution capped 3-66ms vs 50-482ms before);
>   225Hz clean over 5 minutes (zero `did not ack`, `cmd()` capped 63.1ms, one unrelated
>   pre-existing shared-memory-read-race `proximity_stale` — see AGENTS.md). **`IMU_POLL_HZ` is now
>   live at 225.0.**
> - **What DID survive the first revert, because it's correct at any configured rate:**
>   `drivers/ICM20948.py`'s "late" threshold and percentile histogram were hardcoded to a 100Hz
>   assumption (absolute ms values) since 2026-07-22 — silently wrong at any other rate. Generalized
>   to scale with the reader's own `poll_hz`, verified to reproduce the exact original 100Hz values
>   bit-for-bit (no behaviour change at 100Hz) and to correctly flag a concrete case that used to
>   slip through (a 12ms gap: 1.2x nominal at 100Hz, ~2.7x nominal at 225Hz). 5 unit tests.
> - **Idle-only numbers from the FIRST (reverted) attempt, kept for the record:** IMU mean 218.2Hz
>   (a ~3% shortfall vs the 225Hz target even at idle), worst gap essentially unchanged in absolute
>   terms (21.8→22.4ms). This is exactly why idle-only testing looked like a clean win the first
>   time — the motion regression was invisible at idle.
> - **2026-08-26 follow-up: a second real contributor, found via a new `cmdlock(...)` field that
>   separates `cmd(...)`'s bundled duration into lock-wait vs actual hold time.** One
>   `move_servo_position()` call is 4 real I2C transactions, not 1 (2 of them a redundant hardware
>   read of a bit that's already set) — cached, cutting it to 2 (`drivers/servo.py`). Hold time
>   itself stayed small even under load (1.5-1.8ms mean), confirming the transaction is fast; what
>   degraded the IMU was queue wait during a burst (8.2-8.9ms mean, up to 27ms) — `_FairLock` has
>   no concept of OS thread priority, so a burst of low-priority servo sub-transactions can delay
>   the IMU regardless of its higher rtprio. Root cause of the bursts: `robo cam center` and
>   robotmain's idle re-centre routed "return home" through a smooth 1deg/20ms sweep instead of one
>   instant write — fixed with `servoJump()`. Also cut `robo map`'s hazard-sweep pan positions 7→5
>   (`MAP_HAZARD_SWEEP_STEP_DEG` 10→15). Re-measured: the same test that produced 81-83 commands
>   for one recenter now produces 1. 430 tests pass, ruff/pyright clean.
> - **Still open — see AGENTS.md's "STILL OPEN" note.** None of the above made the rate steady,
>   only fixed the specific failure modes it was causing. Next candidates: get the wait/hold
>   breakdown for the sensor threads themselves (not just servo) under real driving load; consider
>   whether `_FairLock` needs to be priority-aware; check whether the idle shortfall against 225Hz
>   is overhead rather than contention, since it exists even with nothing else running.
> - 430 tests pass, ruff/pyright clean (see AGENTS.md for detail).

### Step 2 — camera capture timestamp (Gap A)
**Independent of the IMU side; can be measured on its own against Step 0's isolated baseline.**
1. Add a `ts` field to `ImageBundle` (`vision/pipeline.py`). Before committing to a plain
   `monotonic()` stamp, check whether picamera2/libcamera's frame metadata exposes
   `SensorTimestamp` (a kernel/ISP-sourced exposure timestamp) — if it does, use it; it is immune
   to the userspace scheduling jitter a software stamp is subject to. Note it is referenced to
   `CLOCK_BOOTTIME`, not `CLOCK_MONOTONIC` — measure and apply the fixed offset once at startup,
   don't assume it's zero.
2. **Split capture from detection into separate threads.** Currently one serial loop in
   `vision_proc.py` runs capture then every enabled detector before anything is published — for
   face-detection mode that's up to ~650ms of detector time sitting between the real exposure and
   whatever timestamp eventually gets attached. Capture+stamp must not wait behind that.
3. **Give the capture thread `SCHED_FIFO`**, mirroring the i2c child's existing pattern. Detectors
   stay on CFS/nice — they don't need real-time priority and giving heavy CPU-bound CV work RT
   priority risks the exact "equal-priority-starves" failure mode already documented and fixed
   once for the sensor threads (AGENTS.md).

**Validation before moving to Step 3:** a standalone capture-only harness logging `ts` across many
frames, checking for plausible cadence and no unexplained multi-frame gaps — this is a camera-only
check, no IMU history involved yet.

> **✅ DONE AND HARDWARE-VALIDATED 2026-08-25.** Live, no feature flag needed (unlike Step 1 —
> nothing here has a hardware failure mode that needs a fallback path; a missing `SensorTimestamp`
> key already degrades to the old `monotonic()` behaviour on its own, see piece 1 below).
>
> - **Piece 1 (timestamp):** confirmed `SensorTimestamp` is real on this hardware by direct
>   inspection (a standalone script, `robot.service` stopped, real camera) rather than trusting
>   memory of the picamera2/libcamera docs: `picamera2`'s per-frame metadata (via
>   `capture_request()`, not the old `capture_array()`) has a `SensorTimestamp` key, nanoseconds
>   since boot. **Measured, not assumed: `SensorTimestamp` ran ~47-51ms AHEAD of when
>   `capture_request()` actually returned control to Python** — i.e. that much of the OLD
>   post-capture `monotonic()` stamp was pure software reporting latency, not real frame age. Also
>   measured the `CLOCK_BOOTTIME`-`CLOCK_MONOTONIC` offset directly rather than assume it: **~0 on
>   robot1** (this Pi has apparently never suspended), but `vision/pipeline.py::
>   _get_boottime_monotonic_offset_sec()` still measures it once at first use and caches it, since
>   that's a property of this boot's uptime history, not a guarantee for every future boot.
>   `ImageBundle` gained a required `ts` field (forces every construction site to be explicit about
>   where its timestamp comes from, rather than silently defaulting to "now"); `capture_bundle()`
>   now uses `capture_request()` + `get_metadata()` + `make_array("main")` from the SAME request,
>   guaranteeing the array and its timestamp actually correspond to one frame. Falls back to
>   `monotonic()` if `SensorTimestamp` is absent or metadata isn't dict-like — a missing precise
>   timestamp degrades gracefully rather than raising.
> - **Pieces 2+3 (thread split + SCHED_FIFO):** new `_LatestBundle` in `vision/vision_proc.py` — a
>   lock-protected single-slot handoff, same "always want the newest sample, never a queue"
>   discipline `procs/shm_slot.py` uses across a process boundary, just in-process here. A new
>   `vision-capture` thread runs `capture_bundle()` in a tight loop (it naturally paces itself to
>   the camera's real cadence, since `capture_request()` blocks on the camera rather than
>   busy-spinning — exactly the precondition `procs/sched.py` requires before SCHED_FIFO is safe)
>   and gets real-time priority (`VISION_CAPTURE_RT_PRIORITY = 5`, new `config.py` constant, lower
>   than the i2c child's sensor tier of 10 since it's a different process on a different CPU set
>   with no direct contention). The detector loop reads whatever `_LatestBundle` holds and skips
>   re-running detectors when `bundle.ts` hasn't changed since the last pass — the same
>   stale-data-reissue class of bug AGENTS.md already documents and fixed once for `vision_proxy`
>   consumers, now guarded against at this layer too.
> - **A real, deliberate side effect worth knowing:** the published `child_ts` (both metadata and
>   stream slots) is now `bundle.ts` (true capture instant) instead of the moment publishing
>   finished, so every `vision_proxy.py` age accessor (`_age_of()`, used by
>   `latest_tags_age_sec()`/`latest_faces_age_sec()`/etc.) now reports TRUE capture-to-read
>   latency instead of understating it by exactly the detector+encode time. This is precisely what
>   Gap A is for, not a bug — but `behaviors/map_space.py` compares `latest_tags_age_sec()` against
>   `MARK_TAG_STALE_SEC` (0.5s); real added latency here is apriltag detection (53-114ms,
>   AGENTS.md) + encode (10-16ms), comfortably inside that margin. Not a reason to retune it
>   reflexively, but the next person looking at `MARK_TAG_STALE_SEC` should know the number it's
>   compared against changed meaning on this date.
> - **Validated on hardware:** a standalone capture-only harness (10 frames, real camera,
>   `robot.service` stopped to avoid contending for the exclusive camera resource) confirmed
>   shape/dtype identical to the old `capture_array()` path, monotonically increasing `ts`, and
>   clean ~31.4ms cadence (the camera's real native rate at this resolution/format — no
>   unexplained multi-frame gaps). Deployed and watched through a full restart plus an extended
>   idle window: `vision-capture: SCHED_FIFO priority=5` armed cleanly, `[TELEMETRY][sensors]
>   vision` shows `capture(dur=~31ms)` now cleanly isolated from detector timing (previously
>   commingled in one serial measurement), zero errors, the `/stream` endpoint verified serving
>   real MJPEG data throughout. 369 unit tests pass (13 new: `test_vision_pipeline_ts.py`,
>   `test_vision_latest_bundle.py`), ruff/pyright clean.

### Step 3 — the cross-process history and query API (Gap C)
**Only build this once Steps 1 and 2 individually produce trustworthy timestamps.** Building the
ring buffer/query mechanism first would make it impossible to tell whether a bad `query_at()`
result is the interpolation logic or one of the underlying timestamp sources still being noisy.

New shared-memory slot, same `ShmSlot` pattern as the existing sensor slot (single writer — the
i2c child — many readers). Payload: a bounded ring buffer of `(monotonic_ts, cum_heading_deg)`
tuples, published at the IMU's own (now event-driven) sample rate. New module
`mapping/timebase.py` (dependency-free, importable without hardware, like `drivers/tilt.py`):
- `TimebaseWriter` — owns the ring buffer, called from the i2c child's IMU thread on each new
  event-driven sample.
- `TimebaseReader.query_at(ts) -> float | None` — attaches to the slot from any process (mirrors
  the existing pattern at `vision_proc.py:290`, where the vision process already attaches to the
  i2c child's sensor slot as a second reader), interpolates between bracketing samples, returns
  `None` (not a guess) if `ts` falls outside the buffered window — fail-closed, same discipline as
  `PROXIMITY_MAX_AGE_SEC` elsewhere in this codebase.

Config additions:
```python
TIMEBASE_HISTORY_SEC   = 2.0     # ring buffer depth; must exceed worst-case capture-to-query latency
TIMEBASE_SLOT_NAME      = "timebase_imu"
TIMEBASE_MAX_SAMPLES    = 512    # sized for TIMEBASE_HISTORY_SEC at the IMU's configured rate, plus headroom
IMU_INT_GPIO            = 7      # BCM 7 / physical pin 26 (CE1) -- confirmed wired on the Auto pHAT
```

**Validation before moving to Step 4:** unit tests (interpolation correctness, out-of-window
`None`, wraparound, concurrent write-during-read) with no hardware; then the standalone dev-tool
check described in §5 below.

> **✅ DONE AND HARDWARE-VALIDATED 2026-08-25.** `TIMEBASE_ENABLE = True`, running live on robot1.
> Implementation deviated from this section's original config-name sketch in one place, discovered
> during the build rather than assumed away — see below — everything else matches.
>
> - **Module:** `mapping/timebase.py` — `TimebaseWriter`/`TimebaseReader` exactly as specified,
>   plus a standalone `query_at(samples, ts)` function the reader delegates to, split out
>   specifically so interpolation could be unit-tested against a synthetic list with no `ShmSlot`
>   involved at all, per this section's own validation instruction. 20 new unit tests
>   (`test/test_timebase.py`, `test/test_icm20948_timebase.py`): interpolation (exact match,
>   midpoint, uneven fractions, multi-segment), out-of-window `None` on both ends, ring-buffer
>   eviction ("wraparound" — the oldest sample correctly aging out once the buffer is full), a
>   concurrent write-while-read stress test (writer and reader threads hammering the same real
>   `ShmSlot` simultaneously, asserting no exceptions and no garbage results), and the
>   `ICM20948Reader` wiring itself (records on every sample including during bias warmup, recorded
>   value matches `heading_deg_total` exactly, a `None` writer is a true no-op).
> - **Wiring:** `ICM20948Reader.poll_once()` snapshots `heading_deg_total` while still holding its
>   lock (one attribute read, negligible) but calls `timebase_writer.record()` AFTER releasing it,
>   so the heavier publish (a pickle of up to 512 tuples) can never extend how long that lock is
>   held. Recorded on EVERY sample regardless of whether it came from the interrupt-driven path or
>   the polling fallback, so the two sampling modes can't diverge in what gets published. The
>   `ShmSlot` + `TimebaseWriter` are constructed inside the i2c child itself (`drivers/i2c_proc.py`,
>   new `timebase_kwargs` parameter mirroring the existing `tilt_kwargs` pattern) rather than
>   hoisted to the parent like the main sensor slot — nothing outside the i2c child holds a
>   long-lived reference to this slot yet (no live consumer, see the scope boundary in Section 7),
>   so there is no cross-restart persistence requirement to justify the parent-side complexity that
>   pattern exists for. The slot's name rides along in the existing periodic snapshot payload
>   (`timebase_slot_name`) rather than a new command, since anything that already attaches to that
>   slot can read it from there for free.
> - **Real finding — measured, not assumed, before deploying to the IMU's hot path:** a bare
>   `pickle.dumps()` of a 512-tuple buffer benchmarked at **~0.29ms**, versus the ~10ms period of a
>   ~100Hz sample — roughly 3% overhead per sample. This is a structurally different risk than
>   Step 1's edge storm: it is driven by the already-rate-limited `poll_once()` call itself, not by
>   an independent, uncontrolled interrupt source, so there is no equivalent "80x flood" failure
>   mode possible here. Deployed and measured on hardware anyway, same idle `[TELEMETRY][i2c]`
>   methodology as every other step: IMU mean **101.9 Hz** (identical to Step 1/2's number), worst
>   gap **21.8ms** (vs Step 1's 20.0ms — a small increase inside normal run-to-run variance already
>   seen across this plan's own measurement windows), late-sample windows **7/91** (vs 1/93 —
>   somewhat higher but still far below the pre-Step-1 baseline of 27%). Zero new errors; the one
>   recurring `i2c rate log error: 'NoneType' object has no attribute 'get'` is the same
>   pre-existing, unrelated, one-off bug already flagged under Step 0 and untouched by this work.
> - **Config, deviated from this section's original sketch in one place:** `TIMEBASE_ENABLE`,
>   `TIMEBASE_HISTORY_SEC`, `TIMEBASE_MAX_SAMPLES` all landed as sketched. **`TIMEBASE_SLOT_NAME`
>   was dropped** — `ShmSlot(create=True)` does not actually support a caller-supplied name (it
>   lets the OS assign one, exactly like the main sensor and vision slots), so a fixed config-string
>   name was never implementable as literally written; this was discovered while implementing, not
>   assumed away in advance. `IMU_INT_GPIO` was also not re-added under that name — Step 1 had
>   already landed the equivalent (`IMU_INT_GPIO_LINE`/`IMU_INT_GPIO_CHIP`) before this section's
>   config sketch was written against; using the already-shipped names avoided a confusing
>   duplicate.
> - **Dev-tool validation (§5):** new `tools/timebase_debug.py`, modeled on
>   `tools/spin_calibrate.py`'s standalone-hardware style (`robot.service` stopped, a real
>   `SensorHub` built directly via `create_default()`, not attached to the live service). Captures
>   real camera frames via `capture_bundle()` (Step 2), queries `TimebaseReader.query_at(bundle.ts)`
>   through a SEPARATE attach-by-name `ShmSlot` (exercising the real cross-process-capable read
>   path, not just the writer's own in-memory buffer), and logs both alongside the hub's live
>   `heading_deg_total`. **Run on hardware, robot stationary, 15s: 75 samples, ZERO out-of-window
>   `None` results, live-minus-queried gap mean 0.001° (min −0.006°, max 0.010°), smooth
>   progression with no erratic jumps.** Exactly the "smoothness/agreement, not absolute accuracy"
>   check this section calls for — there is no independent ground-truth device for sub-frame
>   heading, so this is the right-shaped validation, not a compromise.

### Step 4 — end-to-end calibration and the real numeric answer
**Requires an operator present for repeated spins — see §4.** Only now does the spin-onset
fiducial calibration protocol (correlate a sharp motion onset across repeated spins to measure the
actual camera-IMU offset and jitter) become meaningful — every piece it depends on has already
been independently validated. This produces the real number to compare against the pixel-derived
VIO budget (roughly sub-millisecond at full spin rate, several milliseconds during ordinary
driving — see the design discussion this plan is drawn from). **This number, not a qualitative
feeling, is what decides whether `Documentation/RT_KERNEL_PLAN.md` is ever needed.**

> **⚠️ HARNESS DONE AND HARDWARE-VALIDATED, 2026-09-06/08 — but the number it produces is only
> half-trustworthy, and that half is not the half `Documentation/RT_KERNEL_PLAN.md` needs. Do not read this as
> Step 4 having answered its own question.**
>
> New `tools/timebase_calibrate.py` (standalone, `robot.service` stopped, same pattern as
> `tools/spin_calibrate.py`/`tools/timebase_debug.py`). No printed marker needed — the "fiducial"
> is the motion onset itself: for each of N repeated spins, a background thread records
> frame-to-frame pixel difference (real `SensorTimestamp`, Step 2) and a second thread polls the
> real cross-process Timebase ring buffer (Step 1/3, the same slot a VIO consumer would query) for
> local heading-rate. Each rep's visual onset and IMU onset are independently found via a
> per-rep stillness-baseline threshold (mean + 6σ), then `offset = visual_onset_ts - imu_onset_ts`.
> Validated against synthetic data before trusting it on hardware (injected known onsets, recovered
> within one sample period on both sides).
>
> **Run twice, 15 reps each, 90°/speed 0.8, hardwood, both 15/15 reps usable:**
>
> | | OV5647 (rolling shutter, 2026-09-06) | OV9281 (global shutter, 2026-09-08) |
> |---|---|---|
> | mean offset (bias) | +16.85 ms | +17.05 ms |
> | stdev (jitter) | 8.42 ms | 9.24 ms |
> | measured frame period | 31.40 ms (31.84 fps) | 33.33 ms (30.00 fps) |
> | period/√12 (pure quantization prediction) | ~9.1 ms | ~9.6 ms |
>
> **The mean (systematic bias) is a real, trustworthy result** — it reproduced within 0.2ms across
> two completely different camera sensors, which is good evidence it reflects genuine pipeline
> latency (capture→publish→read path), not noise.
>
> **The jitter number is NOT a real result — it is the measurement's own resolution floor, not
> the thing being measured.** Both runs land almost exactly on the pure frame-quantization
> prediction (period/√12), regardless of shutter type. **Switching to global shutter did not
> reduce jitter, because rolling-shutter skew was never the dominant error term — single-frame
> onset-detection quantization was, both before and after the camera swap.** We do not know the
> true underlying camera-IMU jitter; we only know it is at or below ~9ms, the current measurement
> floor. A mechanical-vibration contribution (camera/pan-tilt mount reacting to spin-onset chassis
> jerk — the same class of effect the tip detector's `IMU_TILT_FILTER_TAU_SEC` EMA already exists
> to filter on the IMU side) is plausible but equally unmeasurable below this same floor.
>
> **Getting a real jitter number needs a methodology change, not another hardware swap**: a
> higher-frame-rate capture mode, or sub-frame onset interpolation (e.g. fitting blur magnitude
> across frames instead of a single threshold-crossing). Not done. Do not chase this speculatively
> — see the Status section's call on why this is deliberately deferred rather than fixed now.
>
> **Operator decision 2026-09-08: close out Step 4 with this result rather than iterate further
> right now.** No VIO consumer exists yet to derive a concrete tolerance from, so there is nothing
> actionable to check the still-unresolved jitter number against; building a first-draft VIO is
> what will determine whether the jitter-measurement problem is worth solving at all. See §10.

---

## 4. Operator tasks — what needs you specifically, and how to recover if Step 0 goes wrong

Everything else in this plan (driver code, config, unit tests, service restarts, log watching) is
executable the normal way this repo is already worked on — the sshfs-mounted `robosrc` path plus
`ssh user@robot-hostname` for restarts/validation, per `AGENTS.md`'s standard workflow. The items below
differ: either they need hands on the physical hardware, or they carry enough boot risk that an
operator should apply and confirm them, not run them unattended over SSH.

### 4.1 Step 0 — applying the CPU isolation boot parameter
This is a `/boot/cmdline.txt` edit — a single line, on the Pi's boot (FAT32) partition, not inside
the git repo. Recommended change: add
```
isolcpus=3 nohz_full=3 rcu_nocbs=3
```
to the existing line in `/boot/cmdline.txt` (or `/boot/firmware/cmdline.txt` on newer Raspberry Pi
OS layouts — check which exists first). `3` matches `PROC_SENSOR_CPUS` exactly; do not isolate
more than this one core.

**Before editing, back up the file, while still logged in and working:**
```
sudo cp /boot/cmdline.txt /boot/cmdline.txt.bak
```
(adjust the path if this Pi uses the `/boot/firmware/` layout — back up whichever file you're
about to edit).

Then edit, reboot, and confirm:
- The robot boots and you can SSH in normally.
- `robot.service` is active (`systemctl --user status robot.service`) and logs look clean for at
  least 20 seconds (`journalctl --user -u robot.service -f`), per the usual post-restart check.
- Only once both of those are confirmed should Step 1 begin.

### 4.2 Recovery if the robot doesn't come back up cleanly after the Step 0 reboot
The boot partition is plain FAT32 — readable and writable from any other computer (Windows, Mac,
or Linux) by physically removing the SD card. This works regardless of what state the Pi's Linux
installation itself is in, because you're not booting into it to fix it.

1. Power off the robot, remove the SD card, and insert it into another computer (a USB SD-card
   reader if the computer has no built-in slot).
2. The boot partition mounts on its own (it's FAT32, no special tooling needed) and shows
   `cmdline.txt` (or `firmware/cmdline.txt`) directly at the top level.
3. **Fastest fix**: delete the edited `cmdline.txt` and rename `cmdline.txt.bak` back to
   `cmdline.txt` — this restores the exact pre-change state.
   **Manual fix, if you'd rather just remove the added parameters**: open `cmdline.txt` in any
   plain text editor and delete the `isolcpus=3 nohz_full=3 rcu_nocbs=3` you added, leaving
   everything else on that line exactly as it was — it's a single line, so this is a small, safe
   edit to make by hand even without the backup.
4. Eject the card properly, reinsert it into the robot, and power on. This does not require
   reflashing or reinstalling anything — the rest of the SD card (including `robot.service`, the
   repo, everything) is untouched by this whole procedure.
5. If it still doesn't come up cleanly after restoring `cmdline.txt`, the cause isn't this change —
   stop and investigate separately rather than continuing to iterate on boot parameters.

### 4.3 Step 4 — physical presence for the calibration spins
The spin-onset fiducial protocol needs an operator present to run and observe repeated physical
spins, the same way `tools/spin_calibrate.py --assess` already requires a human-observed ground
truth rather than trusting a commanded angle. No remote/unattended substitute for this step.

### 4.4 Worth a heads-up, not a hard requirement
Step 1 adds a new Python dependency (`gpiod`, for kernel-timestamped GPIO edge events) to
`~/robot/robotenv`. This is a routine `pip install` in the existing venv and can be done over SSH
like any other dependency change in this repo — flagged here only so it doesn't arrive as a
surprise the next time `pip list` is checked, not because it needs special handling.

---

## 5. How to test each step, per the repo's own "instrument before wiring it live" rule
(the same discipline `Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md` §13.4 already prescribes for `visual_place.py`)

**Nothing in Steps 0–3 touches `behaviors/`, `navigation/`, or `mapping/proc.py`'s `_FORWARDED`
whitelist.** Read-only instrumentation layered on top of what already runs, validated in the order
above:

1. **Step 0**: boot + service-restart validation only, per §3/§4 above.
2. **Steps 1–2**: unit tests where hardware isn't required; live logging-only validation where it
   is — nothing acts on a value yet, only records it, mirroring the discipline already used for
   `[TELEMETRY][i2c]`.
3. **Step 3**: unit tests against a synthetic ring buffer, then a standalone dev tool (modeled on
   `tools/scan_match_debug.py`/`tools/spin_calibrate.py`) that captures a frame with its Step-2
   timestamp, queries `query_at()`, and logs the result alongside `MotionEstimator`'s live
   cumulative heading for internal-consistency comparison — no external ground truth device exists
   for sub-frame "true" heading, so this checks smoothness/agreement, not absolute accuracy.
4. **Step 4** is the first point at which anything resembling "accuracy" is actually measured, by
   design — everything before it is plumbing validation.
5. **Only after all four steps and the soak test below look clean** does this plan's scope end.
   Wiring an actual VIO fusion consumer on top is separate, future work.

---

## 6. Stability soak test — what "stable" means, concretely

This repo has a real history of bugs that only a long unattended run surfaces (the i2c-child fd
leak found on a ~19h run; AGENTS.md's "no long unattended soak" caveat, twice). Run this **after
Step 3**, on the full stack built so far (Steps 0–3, not yet Step 4's calibration protocol, which
needs an operator present for repeated spins):

- **No fd/memory leak** from the new `ShmSlot` attach pattern in the vision process, or from the
  new `gpiod` edge-detection handle in the i2c child. Same method that caught the `vl53l5cx` leak —
  long run, watch fd count.
- **No regression to existing sensor rates** from adding the interrupt handling and per-sample shm
  publish to the i2c child's real-time thread — compare against Step 0's baseline, not the
  original pre-isolation numbers.
- **Monotonicity and buffer correctness** under sustained writes — the ring buffer's wraparound
  must never reorder or duplicate samples.
- **Graceful staleness, not silent wrongness** — a stalled writer must age out to `None` in
  `query_at()`, never serve a frozen or extrapolated value.
- **CPU/memory overhead bounded and measured**, reported next to the existing
  `[TELEMETRY][i2c]`/`[TELEMETRY][sensors]` lines.

**Duration target: hours, not minutes**, given both prior long-run bugs in this repo surfaced well
past the 20-second post-restart check used for ordinary changes.

> **✅ DONE 2026-09-08.** 20.5h idle run on the live Steps 0–3 stack (started 2026-09-06 21:46,
> checked 2026-09-07 18:16), same `robot.service` PID the entire time — zero restarts, zero
> supervisor kills, zero crashes. 268,069 log lines scanned: zero tracebacks/OOM/fd-exhaustion/
> CRITICAL entries. **fd count flat at 189** across the whole process tree for the full duration —
> no drift in either of the two leak candidates this plan named (vision's `ShmSlot` attach, the
> i2c child's `gpiod` handle). Per-process RSS was statistically indistinguishable from a fresh
> boot on every child, including both leak candidates. The only recurring log entry was the
> pre-existing, already-documented benign `'NoneType' object has no attribute 'get'` rate-log race
> (524 times, ~once every 2.3 min, self-recovering every time, unrelated to this work). One useful
> side finding: zero left-proximity errno 5/121 flakiness during 20.5h idle, versus 12–19
> occurrences in every active-driving window tested earlier — that recurring issue is motion/load
> correlated, not spontaneous background noise. **Monotonicity/staleness (the ring-buffer-internal
> checks) were not independently re-exercised here** — those were unit-tested in Step 3 and nothing
> in this idle run would have caught a regression in them; covered again incidentally by Step 4's
> harness, which reads the real cross-process slot continuously.

---

## 7. Explicit scope boundary

Do **not**, as part of this plan:
- Change `BATTERY_*`, `SPIN_*`, or any existing pose-correction constant or code path.
- Wire `query_at()` into anything that currently drives motion or updates the map.
- Raise `VIDEO_STREAM_FPS` or change detector mode defaults.
- Attempt camera/IMU hardware-triggered sync (FSYNC/STROBE) — set aside per §1.
- Attempt the PREEMPT_RT kernel work in the same effort — that's `Documentation/RT_KERNEL_PLAN.md`, gated on
  Step 4's measured result, not bundled here.

This plan produces a piece of tested, standalone infrastructure, built and measured in the
sequence above so each step's contribution is attributable. Whether/when to build VIO fusion on
top of it is a separate decision, made with Step 4's real numbers in hand.

---

## 8. Relationship to other planning docs

- `Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md` §13.6 lists IMU/camera sync as a VIO blocker without a plan of its
  own. Once this document's steps land, that section should point here rather than re-describing
  the problem, per this repo's own "update docs as work lands" rule (`AGENTS.md`, closing section).
- Separately, and not addressed by this plan: `Documentation/plan-archive/NAV_MAP_UPGRADE_PLAN.md` §13.5 step 1 (scan-match)
  currently reads as a validated cheap win. It is not — see `Documentation/plan-archive/SLAM_PLAN.md`'s Phase 4 write-up
  (2026-08-06 drive tests never beat dead-reckoning, one run made pose estimation worse). Still
  outstanding, independent of Timebase.

## 9. Relationship to `Documentation/RT_KERNEL_PLAN.md`
`Documentation/RT_KERNEL_PLAN.md` is the escalation path if Step 4's measured offset/jitter is still outside the
required budget after Steps 0–3 are fully built and measured. It is explicitly gated on that
number existing — do not start it speculatively. See that document's own status section.

## 10. Status
**Step 0 done and validated 2026-08-25** (see the note under Step 0 above) — `isolcpus=3` applied
and confirmed real; `nohz_full`/`rcu_nocbs` confirmed inert on the stock kernel; idle and
under-motion baselines captured, statistically flat versus the pre-Step-0 numbers.

**Step 1 done and hardware-validated, 2026-08-25.** `IMU_INT_ENABLE = True`, running live on
robot1. 39 new unit tests, 356 total pass, ruff/pyright clean. Three real problems found and
fixed along the way (GPIO7/SPI0 conflict, a ~9kHz interrupt storm from the DLPF-bypassed sensor
default, and a `writeByte()` return-value trap) — see the note under Step 1 above for the full
story; do not skip it if this path is ever touched again. Measured result: IMU worst-gap −24%
idle and under motion, late-sample windows down roughly an order of magnitude, zero errors, no
escape/bind regressions.

**Step 2 done and hardware-validated, 2026-08-25.** Camera capture now uses `SensorTimestamp`
(kernel/ISP-sourced, measured ~47-51ms more accurate than the old post-capture `monotonic()`
stamp) and runs on its own `SCHED_FIFO` thread inside the vision process, decoupled from detector
latency (up to ~650ms in face mode). 13 new unit tests, 369 total pass, ruff/pyright clean. No
feature flag — nothing here has a hardware failure mode without an automatic fallback. Real,
deliberate side effect: `vision_proxy.py` age accessors now report true capture-to-read latency
instead of understating it; `behaviors/map_space.py`'s `MARK_TAG_STALE_SEC` (0.5s) has comfortable
margin over the added ~65-130ms, not touched.

**Step 3 done and hardware-validated, 2026-08-25.** `TIMEBASE_ENABLE = True`, running live on
robot1. New `mapping/timebase.py` (`TimebaseWriter`/`TimebaseReader`), wired into the i2c child's
IMU reader on every sample (interrupt- or poll-driven, uniformly). 20 new unit tests, 389 total
pass, ruff/pyright clean. Measured the publish cost before deploying to the hot path (~0.29ms per
sample, ~3% of a 100Hz period — a bounded, rate-limited cost, structurally unlike Step 1's
uncontrolled edge storm) and confirmed no regression after: IMU mean 101.9Hz unchanged, worst gap
21.8ms (vs 20.0ms, inside normal variance), zero new errors. New `tools/timebase_debug.py` dev
tool confirmed the whole cross-process query path on hardware: 75 samples, zero out-of-window
`None` results, live-vs-queried gap ~0.001° with smooth progression. One deviation from this
plan's original config sketch, found while implementing: `ShmSlot` doesn't support a
caller-supplied name, so `TIMEBASE_SLOT_NAME` was dropped in favor of the same dynamic-name +
discover-via-payload pattern every other slot in this codebase already uses.

**Section 6 soak test done 2026-09-08** (see the note under Section 6 above) — 20.5h idle, zero
crashes, fd count flat, RSS indistinguishable from a fresh boot on every process including both
named leak candidates.

**Step 4 harness done and hardware-validated, 2026-09-06/08** (see the note under Step 4 above) —
run twice (OV5647, then OV9281 after the camera swap), 15/15 usable reps each time. Systematic
bias is a real, reproducible result (~17ms, agrees within 0.2ms across two different cameras).
**Jitter is not** — both runs measure almost exactly the pure frame-quantization floor
(period/√12) regardless of shutter type, meaning rolling shutter was never the dominant error term
and the true camera-IMU jitter remains unknown, only bounded at "≤ the ~9ms floor." A possible
mount-vibration contribution is equally unmeasurable below that same floor.

**This plan's build-and-instrument scope is closed as of 2026-09-08, on this basis**: Steps 0–3
are merged and hardware-validated, the soak test is clean, and Step 4's harness works and produced
the one number it's currently capable of trusting (the bias). The jitter number is deliberately
left unresolved rather than iterated on further right now — there is no VIO consumer yet to derive
a concrete tolerance from, so refining the jitter measurement (higher frame rate, sub-frame
interpolation) would be solving a problem whose size is not yet known to matter. `Documentation/RT_KERNEL_PLAN.md`
status is UNCHANGED by this closure: still deferred, still explicitly gated on a real jitter number
existing, which it does not yet. Building a first-draft VIO consumer is the next step, and its
actual precision needs — not a number chosen in the abstract — are what should decide whether the
jitter-measurement problem is ever worth revisiting.
