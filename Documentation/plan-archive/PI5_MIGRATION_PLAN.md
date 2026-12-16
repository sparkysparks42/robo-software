# Raspberry Pi 5 Migration Plan

Status (2026-10-31): **COMPLETE.** `robot2` (`ssh user@robot-hostname`, Bookworm, kernel `6.12.93+rpt-rpi-2712`) is the
robot: a Pi 5 running `robot.service` with camera, IMU, encoder, I2C1, the servo head and the motors on the custom
motor PCB (`hardware/custom-hat-pcb.md`), driving in explore, sweeps and corner escape. Each section's note says what
was decided versus the original recommendation; live pin/config values are in `robot-configs/boot_config.pi5-example.txt`
and `robot-configs/config_local.pi5-example.py`, generic bring-up steps in `Documentation/SETUP.md`. §11 CPU isolation is not possible:
Raspberry Pi OS's kernel is built without `CONFIG_NO_HZ_FULL`.

---

**Original planning context (2026-09-03):** move the working MAX14870 motor setup (Pi 4, driver
migration completed 2026-08-30) to a Raspberry Pi 5, subsystem by subsystem. Not a motor-driver
decision: MAX14870 stays, needing 2 hardware PWM + 2 digital DIR.

- **Pi 4 state:** `drivers/max14870_motor.py`, GPIO5/6 = DIR (plain GPIO), GPIO18/19 = hardware PWM
  via `pwmchip0` channels 1/0 (`MOTOR_LEFT_PWM_CHANNEL=1`, `MOTOR_RIGHT_PWM_CHANNEL=0`).
- **PWM channel/pin map.** Pi 4 (BCM2711) has 2 hardware PWM channels, each at one of two pins
  (PWM0 → GPIO12 or 18; PWM1 → GPIO13 or 19). Pi 5 (RP1) has **4** channels (confirmed via
  `pinctrl set 12-15 a0` and GPIO18/19 via ALT3):

  | Channel | Pin option A | Pin option B |
  |---|---|---|
  | CHAN0 | GPIO12 (ALT0) | *(no alternate)* |
  | CHAN1 | GPIO13 (ALT0) | *(no alternate)* |
  | CHAN2 | GPIO14 (ALT0) | GPIO18 (ALT3) |
  | CHAN3 | GPIO15 (ALT0) | GPIO19 (ALT3) |

  So motor PWM need not live on GPIO18/19 on Pi 5; GPIO12/13 are an equally real option.
- **GPIO12/13 were dead on the Pi 4 boards** (re-confirmed on a second Pi 4 by live toggle test):
  they were the TB6612's PWM pins when it hardware-failed on 2026-07-12 and a dead H-bridge can
  back-feed its GPIOs. That is specific to that chip and board, not RP1. Do not assume they are bad
  on Pi 5, but run `tools/gpio_toggle_test.py` on them before wiring motors to them.

---

## 1. Audio

> **DECIDED, on real robot2 hardware: USB mic + USB speaker, not an I2S DAC** (the same pattern as
> robot1). Motor PWM stayed on GPIO18/19 (§2), so GPIO18-21 were never freed for I2S and the
> original I2S recommendation lost its rationale. `usb_max_current_enable=1` was confirmed
> **actually needed** (fixed an audible dropout at the start of playback). Mixer levels needed the
> same USB-speaker calibration pass as `Documentation/SETUP.md` §3.

Pi 5 has no analog audio jack (removed for the PCIe FPC connector). The options considered:

| Option | Pins used | Verdict |
|---|---|---|
| **I2S DAC board** (PCM5102/PCM5122/MAX98357A) | GPIO18=PCM_CLK, 19=PCM_FS, 20=PCM_DIN, 21=PCM_DOUT | Only conflict-free if motor PWM leaves 18/19 and XSHUT leaves 20/21. **Not used.** |
| **USB audio adapter** | None | **Chosen.** Extends the pattern `audio_pipeline.py` already uses for the mic. |
| DIY analog (PWM + RC filter) | A free PWM channel pair | Hobbyist-grade; not worth building. |
| HDMI audio | micro-HDMI | N/A, no display. |

If I2S is ever wanted, it requires moving motor PWM to GPIO12/13 (or 14/15 if 12/13 fail the toggle
test; costs only UART) and XSHUT off GPIO20/21.

## 2. Motors (MAX14870)

> **DECIDED, deviating from the original recommendation: motor PWM stayed on GPIO18/19**, not
> GPIO12/13, for minimal pin churn (and with USB audio, nothing needed GPIO18-21 freed). Confirmed
> via `pinctrl get 18,19` = `PWM0_CHAN2`/`PWM0_CHAN3`, same physical pins as Pi 4 with different
> channel indices. robot2's `config_local.py` sets `MOTOR_LEFT_PWM_CHANNEL = 3` (GPIO19),
> `MOTOR_RIGHT_PWM_CHANNEL = 2` (GPIO18). The `pwm-2chan` overlay line carries forward unchanged from
> robot1. DIR polarity and PWM response are checked on robot2 (right motor's DIR inverted in software,
> `MOTOR_RIGHT_DIR_INVERT`).

**PWM chip numbering (corrected on real robot2 hardware, 2026-09-14/15).** The original guess that Pi 5
needs `chip=2` (`pwmchip2`) was wrong. RP1 exposes GPIO12/13/18/19 as four **channels (0-3) of the
same single `pwmchip0`**. `pwmchip1` also exists but is a separate PWM peripheral (`1f0009c000.pwm`
vs `pwmchip0`'s `1f00098000.pwm`) not reachable from any header pin this robot uses. So `chip=0`
(`drivers/max14870_motor.py`, unchanged from Pi 4) is correct; only the channel indices need a
per-robot override via `config_local.py` (GPIO12/13 = channels 0/1, GPIO18/19 = channels 2/3).

**Fallbacks, not needed so far:**
- `rpi_hardware_pwm` issue #10 (`Pioreactor/rpi_hardware_pwm`) reports `dtoverlay=pwm-2chan` doing
  nothing on Pi 5 for some users; it works on robot2's current kernel. If it ever fails, use the
  RP1-native one-line-per-pin form `dtoverlay=pwm,pin=<n>,func=4,clock=50000000`.
- PWM export/duty writes want root by default and udev does not reliably fire on export
  (`raspberrypi/linux` #1983), so verify the `99-com.rules` precedent from the Pi 4 bring-up applies.
- ALT-function numbering is inconsistent across sources (`pinctrl` "ALT0" vs overlay `func=4` for
  GPIO12); confirm with `pinctrl get`.
- `pigpio` is ruled out (non-functional on RP1, `joan2937/pigpio` #586/#589). Software PWM
  (`gpiozero`) is a last resort only; the project deliberately moved off it on Pi 4.

**Cold-boot backstop:** on robot2 the custom motor PCB's pull-ups hold both MAX14870 EN lines high
(drivers off) until `robotmain.py` drives them, so the motors cannot spin during boot whatever the PWM
pins do. `robot-configs/boot_config.pi5-example.txt` still carries robot1's `gpio=18,19=op,dl` line; nothing
relies on it.

## 3. I2C (encoder, IMU, both ToF sensors, servo/PCA9685, SCMD, INA226 battery monitor)

> **CONFIRMED on real robot2 hardware.** `dtoverlay=i2c1-pi5,pins_2_3,baudrate=400000` is live and
> telemetry shows `i2c state=0` (nominal). robot2 currently has only the encoder + IMU wired (no
> battery monitor, prox sensors, or 8×8), so I2C1 has not yet carried its full device load.

GPIO2/3 are unchanged for everything except the 8×8 ToF (§12). All device access goes through
Adafruit Blinka (8.37.0), which auto-detects Pi 5 (RP1); no code changes were needed for the devices
staying on I2C1. Verify all devices enumerate with `i2cdetect -y 1` before wiring more.

**Two findings from robot2 bring-up (2026-09-14/15):**
- **`dtparam=i2c_arm=on` is a no-op on Pi 5/RP1.** `pinctrl get 2,3` shows GPIO2/3 muxed to
  SDA1/SCL1 either way, but no `/dev/i2c-1` node exists and `i2cdetect -y 1` fails until the explicit
  `i2c1-pi5` overlay is used (same family as §12's second bus).
- **The `i2c-dev` kernel module isn't auto-loaded** when I2C is enabled by hand-editing `config.txt`
  (unlike `raspi-config`, which adds it to `/etc/modules`). Without it no `/dev/i2c-*` nodes exist even
  though `/sys/bus/i2c/devices/i2c-1` does: `sudo modprobe i2c-dev` for this boot,
  `echo i2c-dev | sudo tee /etc/modules-load.d/i2c-dev.conf` to persist.

## 4. IMU data-ready interrupt (`drivers/gpio_int.py`, GPIO7)

> **CONFIRMED on real robot2 hardware.** `/dev/gpiochip4` exists and is set via
> `IMU_INT_GPIO_CHIP = "/dev/gpiochip4"` in robot2's `config_local.py`; telemetry shows normal IMU
> sampling. Not re-verified: whether `drivers/sensor_hub.py`'s two default-parameter
> `"/dev/gpiochip0"` literals now read from the config constant (grep before assuming); the
> `config_local.py` override alone is enough for pi5-example.

Pi 5's RP1 GPIO controller enumerates at `/dev/gpiochip4`, not `gpiochip0`. A missed `gpiochip0`
literal shows up as "IMU interrupt silently falls back to polling" rather than a crash. Installed
`gpiod` is 2.5.0 (the v2 API this project requires, never `python3-libgpiod` 1.x).

**Still to re-verify:** GPIO7 is free of SPI conflict on Pi 5. `dtparam=spi=off` frees it on Pi 4
(`HARDWARE.md`); RP1's SPI0 pin mux may not enumerate identically. Confirm with `gpioinfo`.

## 5. ToF XSHUT lines (GPIO16 8×8, GPIO20/21 proximity pair)

> **DECIDED, deviating from the original recommendation: XSHUT stayed on robot1's pins** (GPIO20/21
> proximity, GPIO16 8×8), for the same minimal-churn reason as §2. `robot-configs/boot_config.pi5-example.txt`'s
> cold-boot backstops (`gpio=20,21=op,dl`, `gpio=16=op,dh`) carry the same pin numbers forward.
> **Neither the proximity pair nor the 8×8 is wired on robot2 yet**, so there has been no XSHUT/ToF
> hardware validation at all, only inherited boot-time backstop lines. Validate XSHUT behavior and
> the backstops across real power cycles once the sensors are wired, rather than assuming
> robot1-proven behavior transfers.

XSHUT is a plain `gpiozero.DigitalOutputDevice` (gpiozero 2.0 auto-selects the Pi 5 pin factory), so
relocating it later is just `PROXIMITY_LEFT_XSHUT_GPIO`/`PROXIMITY_RIGHT_XSHUT_GPIO` plus the
matching backstop pin numbers in `boot_config.<host>.txt`.

## 6. Camera (OV9281, `vision/pipeline.py`)

> **RESOLVED on real robot2 hardware: working via CAM0.** robot2 runs the **OV9281** mono
> global-shutter sensor (`CAMERA_MODEL = "ov9281"` in `config_local.py`), not OV5647. Bring-up
> initially failed to power the sensor on both CAM0 and CAM1 (suspected cable/seating); now
> `rpicam-hello --list-cameras` reports `ov9281 [1280x800 10-bit MONO]` on CAM0 and telemetry shows
> capture/apriltag/face/person-detection timing at steady 10 Hz. `SensorTimestamp` metadata is
> populated (the detection durations wouldn't be meaningful otherwise), so the PiSP-stack risk this
> section originally flagged did not materialize.

Pi 5 uses two 22-pin CSI connectors (CAM0/CAM1) instead of Pi 4's 15-pin, so a camera cable adapter
may be needed. The code relies on `capture_request()` + the `SensorTimestamp` metadata key and falls
back to `monotonic()` if it is absent (`Documentation/plan-archive/TIMEBASE_PLAN.md`).

## 7. USB (microphone, USB speaker)

> **CONFIRMED.** The mic and USB speaker are both live on robot2 and share one USB current budget;
> §8's `usb_max_current_enable=1` was needed in practice.

## 8. Power supply: USB-C port, non-PD supply (PD not required, CC signaling is)

> **PARTIALLY CONFIRMED.** `usb_max_current_enable=1` is live in `robot-configs/boot_config.pi5-example.txt` and fixed a
> real USB speaker dropout. **Not verified:** the CC1/CC2 resistor wiring on robot2's regulator, or a
> measured voltage/current trace under full load (CPU + camera + motors). Do that together with the
> motor floor test.

Without PD, Pi 5 caps combined downstream USB current at 600 mA by default;
`usb_max_current_enable=1` raises it to 1.6 A/port without PD.

The operator powers robot2 through the real USB-C port from a non-PD 5 V/5 A regulator (not the GPIO
pins), which keeps the Pi's onboard input protection in the loop.

- **The regulator's USB-C connector needs correctly wired CC1/CC2 resistors** to be recognized as a
  valid source at all. CC handles attachment detection, orientation, and a basic non-PD current
  advertisement; a source without proper CC pull-ups can fail to be recognized or power on reliably
  even with correct 5 V on VBUS. A stock phone charger has this built in; a custom regulator on a bare
  USB-C connector must have it wired deliberately.
- **Without PD, Pi 5 assumes only 3 A is available** regardless of the regulator's 5 A rating. That
  affects the USB port budget (fixed by `usb_max_current_enable=1`) but does **not** throttle the
  CPU/GPU/RP1.
- **Cleaner alternative: `PSU_MAX_CURRENT=5000` in the bootloader EEPROM** (`sudo rpi-eeprom-config
  --edit`), NOT `config.txt`. It tells the firmware the true supply capacity (skipping PD
  negotiation) and enables `usb_max_current_enable=1` as a side effect. Optional here.

**Voltage stability under transient load is the real risk**, not supply wattage, given the project's
unexplained history of undervoltage events on the less power-hungry Pi 4. Measure
voltage/current under full load before trusting the regulator unattended. Practical consequence
already observed: brownout reboots under sustained load on non-PD power (`Documentation/SETUP.md` §2 dlib build,
`HARDWARE.md` §5 speaker-volume cap).

## 9. Cooling

> **CONFIRMED installed and active on pi5-example.** `pwm-fan` is an active cooling device; board temp
> measured 43.3 °C in normal idle-ish operation (camera + IMU + I2C, no sustained motor load yet).

Pi 5 needs active cooling under sustained load, and dlib face detection is the project's
dominant CPU cost, so throttling would directly hit it. (Since 2026-10-16, with a Coral
plugged in, face *finding* runs on the Coral; dlib recognition still runs on the CPU. `Documentation/plan-archive/CORAL_PLAN.md`.)

## 10. OS / kernel currency

> **DONE: robot2 runs a fresh Bookworm image, not a cloned SD card.** Debian 12; kernel
> `6.12.93+rpt-rpi-2712`, a materially newer Pi5-specific branch than robot1's `6.1.0-rpi8-rpi-v8`.
> That matters for §11's CPU-isolation flags.

robot1's kernel snapshot (`6.1.0-rpi8-rpi-v8`, 2024-01-25) is close to the Pi 5's October 2023
launch, and RP1 driver maturity (gpiochip4, PWM numbering, PiSP camera stack) kept receiving fixes
afterward. So flash a fresh current Bookworm image via Raspberry Pi Imager, re-clone the repo and
rebuild `~/robot/robotenv` fresh rather than cloning the old SD card. This also avoids silently
missing files an older clone predates.

## 11. CPU / RT scheduling

> **Corrected 2026-11-20.** Only `nohz_full`/`rcu_nocbs` are not possible on Raspberry Pi OS: robot2's kernel
> (`6.12.93+rpt-rpi-2712`) is built without `CONFIG_NO_HZ_FULL`, as robot1's was, so those two do nothing (the Pi 5
> kernel logs `rcu_nocbs` as an unknown parameter). `isolcpus=3` is the one real flag and is part of the
> design: it keeps the scheduler off the sensor core. An earlier version of this note (and the 2026-10-31 TODO
> removal) lumped all three together and concluded the robot could not be isolated, so robot2 ran without it
> until 2026-11-20. `Documentation/plan-archive/TIMEBASE_PLAN.md` measured no significant *latency* win from
> `isolcpus=3` alone on robot1, which is not a reason to leave it off. Both robots now set `isolcpus=3` only.

Pi 5 is still quad-core, so `PROC_SENSOR_CPUS = (3,)` / `isolcpus=3` ports
conceptually unchanged. But Cortex-A76 cores are much faster per core than Pi 4's A72: bus-bound
tuning (`SPIN_RAMP_*`, `IMU_POLL_HZ`, I2C fair-lock numbers) likely transfers, while CPU-bound costs
(vision detector latencies, GIL contention shape, wake-word inference) will shift. Re-run the
measurement instruments (`[TELEMETRY][i2c]`, the vision timing harness) on Pi 5 rather than assuming
Pi-4-era numbers hold. §12's bus split changes what the I2C numbers mean, so re-measure after it.

## 12. Dual I2C bus split: move the 8×8 ToF off the shared bus (Pi 5 only)

> **Not planned.** The 8×8 stays on the shared bus.

Pi 4's I2C0 (GPIO0/1) is reserved for HAT ID EEPROM and unusable here (camera/HDMI in use). Pi 5's RP1
exposes **four independent hardware I2C controllers**:

| Bus | Pins | Overlay |
|---|---|---|
| I2C1 | GPIO2/3 (primary) | `dtoverlay=i2c1_pi5,pins_2_3` |
| I2C0 | GPIO8/9 | `dtoverlay=i2c0_pi5,pins_8_9` |
| I2C2 | GPIO4/5 | `dtoverlay=i2c2_pi5,pins_4_5` |
| I2C3 | GPIO6/7 | `dtoverlay=i2c3_pi5,pins_6_7` |

Only **I2C0 (GPIO8/9, free since `dtparam=spi=off`)** avoids collisions: I2C2/I2C3 would hit the
motor DIR pins (GPIO5/6, §2) and the IMU interrupt (GPIO7, §4).

**Recommendation: move the VL53L5CX (8×8) to I2C0; leave the INA226 alone.** Bus measurements identify the 8×8 as the largest contributor to lock contention, and
disabling it was the one change that measurably helped IMU/encoder sampling. The INA226 polls at
≤1 Hz (negligible bus time) and its past problems (address collision with the servo HAT, stacked
pull-ups) were electrical, which a second bus wouldn't fix.

**What it requires (real code, not just config):**
1. A second `busio.I2C` instance with its own independent lock in `drivers/i2c_mutex.py` (today one
   process-global lock serializes all bus access; sharing it across two buses would recreate the
   contention).
2. `drivers/vl53l5cx.py`/`sensor_hub.py` accepting a bus parameter instead of the implicit shared one.
3. Confirm Blinka's call shape for the second bus on the real Pi 5 (likely explicit pin objects,
   e.g. `busio.I2C(board.D9, board.D8)`); don't guess.
4. `boot_config.<host>.txt`: add `dtoverlay=i2c0_pi5,pins_8_9,baudrate=400000` next to the I2C1 line.
5. Re-measure `[TELEMETRY][i2c]` afterward: it is a new baseline for every device still on I2C1.

Give it the same bench-first treatment as §2 (unit tests, then hardware).

## 13. Migration order (bench-first)

Steps 1-4, 6-10, 12 and 13 are done (step 9 by the PCB's EN pull-ups, §2); step 5 skipped (§12);
step 11 superseded by §1; step 14 done (timings in `README.md` §1.0).

1. Flash a fresh Bookworm image (§10); `apt update && apt full-upgrade`; confirm `rpi-eeprom-update`
   is current.
2. Restore networking identity (see `Documentation/SETUP.md` §1).
3. Clone the repo, rebuild the venv (`Documentation/SETUP.md` §2); confirm `gpiozero`≥2.0, `gpiod`≥2.5, Blinka current.
4. Nothing wired yet: confirm `/dev/gpiochip4` (`gpioinfo`) and `/sys/class/pwm/pwmchip0` exports 4
   channels; run `tools/gpio_toggle_test.py` on bare silicon (covering GPIO12/13 if motors will use them).
5. Write and unit-test the §12 I2C0 bus-split code before wiring anything.
6. Re-wire I2C and confirm all devices with `i2cdetect -y 1` (and the I2C0 bus if split).
7. Re-wire the camera into CAM0; verify `Picamera2` capture + `SensorTimestamp` (§6) standalone first.
8. Wire proximity XSHUT and motor PWM, apply the matching config changes (PWM channel numbers,
   `PROXIMITY_*_XSHUT_GPIO`, `IMU_INT_GPIO_CHIP`), and update `boot_config.<host>.txt`'s backstop pins.
9. Re-validate every cold-boot GPIO backstop (§2, §5) across 2-3 real power cycles.
10. Bench-test motors wheels-lifted (safety rule 1): confirm DIR polarity and PWM response before any
    floor test.
11. ~~I2S DAC~~ superseded by §1.
12. Full unit test suite + ruff/pyright, first real proof the software layer transferred.
13. Full end-to-end floor test last (static → harness → FIFO commands → live motion).
14. Re-measure the CPU-bound timing figures (§11) and the post-split `[TELEMETRY][i2c]` baseline (§12).

---

## References
- Pi 5 RP1 four independent I2C buses (i2c0-pi5..i2c3-pi5 overlays) — https://forums.raspberrypi.com/viewtopic.php?t=383881
- Pi 4 I2C0 (GPIO0/1) reserved for HAT EEPROM — https://learn.sparkfun.com/tutorials/raspberry-pi-spi-and-i2c-tutorial/i2c-0-on-40-pin-pi-boards
- Pololu MAX14870 carrier #2961 — https://www.pololu.com/product/2961
- Pi 5 hardware PWM (4 ch: GPIO12/13/18/19) — https://www.pi4j.com/blog/2024/20240423_pwm_rpi5/
- `rpi_hardware_pwm` library — https://github.com/Pioreactor/rpi_hardware_pwm (its `chip=2` Pi 5 note is wrong for robot2, see §2)
- `dtoverlay=pwm-2chan` no effect on Pi 5 for some users — https://github.com/Pioreactor/rpi_hardware_pwm/issues/10
- Pi 5 `dtoverlay=pwm` single-channel syntax — https://fluxsand.github.io/2.hardware/3.raspberry_pi5_pwm_gpio12.html
- PWM sysfs non-root access / udev event gap — https://github.com/raspberrypi/linux/issues/1983
- `pigpio` non-functional on Pi 5 — https://github.com/joan2937/pigpio/issues/586 and https://github.com/joan2937/pigpio/issues/589
- Pi 5 GPIO/RP1, gpiochip4, RPi.GPIO unsupported — https://raspberry.tips/en/raspberrypi-tutorials/raspberry-pi-5-gpio-rpigpio-not-working-alternatives
- Raspberry Pi audio documentation (no analog jack; I2S/USB/HDMI) — https://www.raspberrypi.com/documentation/accessories/audio.html
- Pi 5 camera connector change (22-pin CAM0/CAM1) — https://www.raspberrypi.com/documentation/accessories/camera.html
- Pi 5 USB Power Delivery white paper (official) — https://pip-assets.raspberrypi.com/categories/685-app-notes-guides-whitepapers/documents/RP-009856-WP-1-USB%20Power%20delivery%20on%20Raspberry%20Pi%205.pdf
- `usb_max_current_enable=1` raises USB port budget without PD — https://forums.raspberrypi.com/viewtopic.php?t=357130
- Non-PD USB-C supply assumes 3 A; CC resistors needed for source recognition — https://forums.raspberrypi.com/viewtopic.php?t=357395
- `PSU_MAX_CURRENT` lives in the bootloader EEPROM config (`rpi-eeprom-config --edit`) — https://forums.raspberrypi.com/viewtopic.php?t=357129
