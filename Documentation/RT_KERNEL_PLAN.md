# PREEMPT_RT Kernel Migration — for tight camera/IMU synchronization

**Status: DEFERRED. Not started, not scheduled. To be workshopped later, after `Documentation/plan-archive/TIMEBASE_PLAN.md`
Approaches 1 and 2 have been built and measured.**

This is the highest-power, highest-risk option discussed for closing the software-side
camera/IMU synchronization gap. Split into its own document deliberately — it is a systemwide
kernel change, not a scoped addition like Timebase, and deserves its own validation plan rather
than being bundled into localization work.

**Read `Documentation/plan-archive/TIMEBASE_PLAN.md` first.** This document is that plan's "Approach 3" — the escalation
path if the measured residual jitter from Approaches 1 (hardware/kernel-sourced timestamps
instead of software ones) and 2 (`isolcpus`/`nohz_full`/`rcu_nocbs` CPU isolation) is still not
tight enough for the camera-IMU timing budget.

---

## 1. What this is

Raspberry Pi OS's default kernel has voluntary/desktop-level preemption, not full preemption. A
correctly-prioritized `SCHED_FIFO` userspace thread can still be blocked by non-preemptible
kernel-space work — interrupt handling, certain locked sections — for periods that, worst case, run
into the tens of milliseconds. The Raspberry Pi Foundation maintains a `PREEMPT_RT`-patched kernel
branch for the Pi 4: under it, nearly the entire kernel becomes preemptible (spinlocks convert to
preemptible mutexes, interrupt handlers run as schedulable threads), and worst-case scheduling
latency for a correctly prioritized thread typically drops to microseconds-to-low-single-digit-
milliseconds on well-tuned embedded systems.

## 2. Why it's deferred rather than pursued now

**Do not start this without a real number from Timebase's Approaches 1 and 2 first.** The whole
point of measuring before this is decided: if hardware timestamps + CPU isolation already land
inside the required budget (see `Documentation/plan-archive/TIMEBASE_PLAN.md`'s pixel-derived analysis — roughly sub-ms at
full spin rate, several ms during ordinary driving), this plan may never need to be executed at
all. Building it speculatively risks the highest-blast-radius change on this robot for a problem
that might already be solved more cheaply.

## 3. The honest cost — read this before getting excited about the upside

**This is a systemwide kernel swap, arguably higher blast radius than the full ROS2 migration
already discussed and rejected in the localization planning conversation.** It touches every
driver this robot depends on:
- The camera ISP/Unicam driver (`vision/pipeline.py`'s entire capture path).
- The I2C driver stack (`drivers/sensor_hub.py`, the entire sensor/IMU/encoder/ToF path).
- **GPIO — including the motor PWM path** (`drivers/max14870_motor.py`; real hardware PWM on
  GPIO18/19, with a gpiozero software-PWM fallback). This is the safety-critical path on this
  robot. `PREEMPT_RT` changes kernel-level timing guarantees system-wide; whether either PWM path
  behaves identically (same duty cycle accuracy, same timing) under a fully preemptible kernel is
  an open question, not an assumption to make.

**The Pi `PREEMPT_RT` branch is community-maintained, not the default Raspberry Pi OS kernel.** It
may lag official kernel/firmware updates, and camera ISP / vendor GPU firmware blob compatibility
with `PREEMPT_RT` has historically had rough edges on Pi hardware. This needs to be verified fresh
against whatever Pi 4 kernel version is running at the time this is picked up — do not assume past
compatibility reports still hold.

## 4. If/when this is picked up — required validation before it goes near a running robot

1. **Never test on the robot's live SD card first.** Use a spare SD card / separate boot
   partition, as for any change with real hardware-safety consequences.
2. **Full regression pass on the safety-critical behaviors before this is trusted for anything
   that moves the robot** — the forward safety gate, spin calibration (`SPIN_ENCODER_INCHES_PER_DEG_*`),
   corner escape, the deadman/hold-cap on manual jog. These were hardware-validated once already
   under the current kernel; a kernel swap invalidates that validation and it must be redone, not
   assumed to carry over.
3. **Confirm the motor PWM path (hardware PWM on GPIO18/19, and the gpiozero software fallback)
   produces bit-identical duty-cycle behavior** under `PREEMPT_RT` before trusting it for motor
   control — measure, don't assume "more preemptible" means "more correct" for this subsystem.
4. **Confirm the camera ISP and I2C drivers load and function at all** under the RT-patched
   kernel before any timing measurement is meaningful — a driver that silently falls back to a
   degraded mode would look like a kernel problem and actually be a compatibility problem.
5. Only after 1–4 pass does re-running Timebase's calibration protocol (the spin-onset fiducial
   correlation from `Documentation/plan-archive/TIMEBASE_PLAN.md` §4) under the new kernel become a meaningful comparison
   against the pre-RT baseline.

## 5. Open questions to resolve when this is actually workshopped

- Which `PREEMPT_RT` kernel branch/version is current and Pi 4-compatible at that time.
- Whether isolating a core (already planned in Timebase Approach 2) is still desired/needed
  under a fully preemptible kernel, or whether `PREEMPT_RT` alone makes it redundant.
- Whether the measured gain (if Approaches 1+2 alone fall short) is actually large enough to
  justify the validation cost in §4 — i.e., redo the cost/benefit call with real numbers in hand,
  not the qualitative reasoning in this document.
