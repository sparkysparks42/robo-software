# Awake and power saving

`POWER_SAVE_ENABLE` enables a robot-wide power policy above the behavior state machine. It defaults
**on after operator verification on 2026-11-09**. Set it to `False` in the installation's untracked
`config_local.py` to disable the policy. `POWER_SAVE_IDLE_SEC` defaults to 15 seconds. Rebuild/install
the native daemon and its Python client when upgrading: the policy uses the `servo_off` command.

Startup is awake. Any accepted command from the shared voice/FIFO/CLI/web queue, including the wake
word and STOP, resets the timer and wakes a saving robot before dispatch. A running behavior, an open
voice conversation, manual drive, applied motor duty, or recent head movement keeps it awake. The
15-second interval starts after that activity ends. A manual camera hold without movement does not
keep it awake. Reading status or watching the web video alone does not count as a command.

Passive person-map updates, object observations, place keyframes and idle tag detection do not reset
the timer. Camera capture, inference, sensor acquisition, audio, mapping processes and fans keep
running. Head-dependent map observations and pose fixes pause while servo PWM is released, since
an unpowered head's aim cannot be trusted. Place keyframes still require a mapping behavior.

On entering power saving:

- The navigation owner requests coast on the stationary motors: MAX14870 EN goes high when wired.
  An active command or stop ramp refuses this request. A request expires after one second so a
  delayed request cannot later release a brake.
- The native bus owner sets PCA9685 full-off on the two head channels. This releases servo holding
  torque by stopping PWM; it does not switch off the servo supply rail.
- Every configured `IR_LED_OUTPUTS` output and `POWER_SAVE_OUTPUTS` output turns off. The latter
  defaults to `("laser",)`. Other outputs keep their state.

On wake, the last applied head positions are written again, even when the requested angles have
not changed. IR LEDs wake off; the IR light logic turns them on once the image has stayed dark for
`IR_LED_HOLD_SEC`. The laser stays off until explicitly commanded on. Motors
are enabled only by the next move.

Ordinary `allStop()` and operator STOP retain controlled deceleration and finish coasting. An
existing safety brake is held until the next move or power saving: ordinary STOP does not release a safety
brake. Floor, hazard and tilt stops still brake immediately, outside ramping. Precision primitive
completion also retains its existing brake to preserve calibrated stopping distance/angle. The tilt
latch continues to require braking on stops while awake; power saving explicitly releases the
bridges but never clears the tilt or forward-motion safety gates. **A coasting robot can roll on
an incline.** Installations without MAX14870 EN wiring cannot coast or disable the bridges; the
existing motor warning reports that limitation.

Each power transition and each successful action logs under `power`, `drivers/servo`, or
`navigation/controller`. Failed actions log separately and retry at five-second intervals, at most
three attempts per transition. A new transition cancels stale retries. Other outputs can still be
switched when one device fails.

## Checking the power state

Power state is recorded in the service journal, not currently in InfluxDB. The existing InfluxDB
`state` tag describes the behavior state; idle can mean either awake or power saving. Watching the
journal does not wake the robot:

```sh
journalctl --user -u robot.service -f --no-pager | grep --line-buffered 'power state:'
```

Look for `power state: awake` or `power state: power saving`, followed by each output action's
success or failure. These report software state and command results, not measured rail current or
servo PWM feedback. GPIO output latch/readback and voltage measurements establish different things;
see the motor EN electrical caveat in [HARDWARE.md](../hardware/HARDWARE.md#custom-motor-pcb-pin-map).

Requirements addressed: SAF-1/2/3/5/9 (STOP, sensor gates and immediate brakes), ARC-1/2/3/5
(device ownership, module boundaries, deferred hardware), ROB-1/2/3 (bounded recovery and useful
logs), CFG-1/3 (configuration ownership), and LOC-3 (head geometry for keyframes).

## Validation and limits

Operator-verified on 2026-11-09 after deployment to the Pi 5 reference installation. The native
daemon rebuilt successfully, deployed imports passed in a fresh process, and both user services
remained running without automatic restarts during observation. Logs confirmed entry into power
saving after 15 seconds idle, both native servo full-off commands, IR/laser shutdown, and motor
coast. An injected `robo stop` restored the head and IR lights, then the robot returned to power
saving after the idle interval. The operator reported both tracks free in power saving and accepted
the feature as complete. No driving commands were issued during these checks.

IR/laser pins read low and right motor EN read high in power saving. Left EN read low despite a
high output latch; the operator measured about 0.9 V. Its electrical diagnosis remains separate
from software completion; reliable left-bridge disable has not been established by that measurement.
See [HARDWARE.md](../hardware/HARDWARE.md#custom-motor-pcb-pin-map).

Headless injected-policy smoke and Python/native syntax checks passed before deployment. Python
regressions cover timeout, wake, busy activity, disabled configuration, bounded failures, brake
retention, refusal during motion/ramping, expiry, and head restoration. The native regression checks
full-off, invalid channels, and restoring the same position. Automated lint, type checks and tests
run in GitHub Actions.

These checks do not establish stopping distance, current savings, every voice/web wake path, or
floor/tilt behavior during live motion after wake. Existing motion safeguards remain in force;
live-motion validation requires an idle robot and a safe test area. Measure consumer current
separately (TODO item 19).
