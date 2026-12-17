# Robo Motor / Power HAT — software view

The custom HAT on every robot (Pi 4 and Pi 5): two MAX14870 motor drivers, the INA226 battery-voltage monitor, four
FET-switched outputs and a Qwiic port. This page covers what the software needs: which GPIO goes where and how the
drivers use them.

**The board design** (KiCad project, form factor, power rails, parts, connectors, layout) and its fabrication files
live in the **`robo-hardware`** repository: `pcb/README.md` (design) and `pcb/production/revA/` (fab, assembly,
ordering BOM). If this pin table and the KiCad files disagree, the KiCad files win; fix this page.

What the board means for software:

- **Battery voltage only:** U1 (INA226 at `0x41`) has no shunt, so `drivers/ina226.py`'s `current_a`/`power_w` read
  about 0 and `BATTERY_SHUNT_OHMS` doesn't matter. Battery voltage, battery % and motor duty compensation work.
- **Safe defaults in hardware:** EN pull-ups hold both drivers **off** until software drives EN low; PWM pull-downs
  brake a floating line; gate pull-downs keep all four outputs **off** while the Pi boots. Details: `robo-hardware`
  `pcb/README.md`, "Electrical defaults the software relies on".
- The HAT's +5V_EXT comes from the robot's 5 V regulator through J1, not from the Pi header.

## Pi header (J40) signals

| Pin | BCM | Net | Goes to |
|---|---|---|---|
| 1, 17 | 3V3 (Pi) | `PI_3V3` | R1–R4 pull-ups only |
| 3 | GPIO2 / SDA1 | `I2C_SDA` | U1 SDA, J8 pin 3 |
| 5 | GPIO3 / SCL1 | `I2C_SCL` | U1 SCL, J8 pin 4 |
| 7 | GPIO4 | `MOT_L_EN` | A1 ~EN (R1 10k pull-up) |
| 11 | GPIO17 | `FAN2_EN` | Q1 G2 → J5 FAN2 (R6 100k pull-down) |
| 12 | GPIO18 (HW PWM ch0) | `MOT_R_PWM` | A2 PWM |
| 18 | GPIO24 | `FAN1_EN` | Q1 G1 → J4 FAN1 (R5 100k pull-down) |
| 22 | GPIO25 | `MOT_L_FAULT` | A1 ~FAULT (R3 10k pull-up) |
| 24 | GPIO8 | `MOT_R_EN` | A2 ~EN (R2 10k pull-up) |
| 29 | GPIO5 | `MOT_R_DIR` | A2 DIR |
| 31 | GPIO6 | `MOT_L_DIR` | A1 DIR |
| 32 | GPIO12 | `AUX5V_EN` | Q2 G1 → J9 AUX5V (R7 100k pull-down) |
| 33 | GPIO13 | `AUX3V3_EN` | Q2 G2 → J10 AUX3V3 (R8 100k pull-down) |
| 35 | GPIO19 (HW PWM ch1) | `MOT_L_PWM` | A1 PWM |
| 37 | GPIO26 | `MOT_R_FAULT` | A2 ~FAULT (R4 10k pull-up) |
| 6, 9, 14, 20, 25, 30, 34, 39 | GND | `GND` | Ground |
| all others | — | no-connect | Reach the HAT above through J40's long pins |

The pins other boards use (26 = GPIO7 IMU interrupt, 36/38/40 = ToF/proximity XSHUT) are
unconnected on this board. They pass straight up J40's pins to whatever sits above.

### Why these GPIOs

The switch enables (GPIO24/17/12/13) leave free SPI (GPIO9–11), the HAT ID pins (GPIO0/1), the UART (14/15) and
**GPIO22/23**, the second I²C bus that works on both Pis (`dtoverlay=i2c6,pins_22_23` on a Pi 4,
`dtoverlay=i2c3-pi5,pins_22_23` on a Pi 5). GPIO17's Pi 4 cold-boot glitch (`HARDWARE.md` §2) can at worst blip FAN2
at power-up; GPIO12/13's fault was specific to robot1's own Pi 4 board. `gpio=4,8=op,dh` in the boot config would
also hold the EN pins high through the firmware stage; the pull-ups already do, so robot2's boot config doesn't set it.

## Software

`config.py`'s defaults are this board's pins; `HARDWARE.md` §2 "Custom motor PCB pin map" has the
pin table and behavior.

- **Motor drivers** (`drivers/max14870_motor.py`): `MOTOR_LEFT/RIGHT_EN_GPIO` (4/8). EN is held high
  (off) until a side is driven, so `stop(brake=False)` coasts. `MOTOR_LEFT/RIGHT_FAULT_GPIO` (25/26): each ~FAULT edge is logged.
- **Switched outputs** (`drivers/power_outputs.py`): `POWER_OUTPUT_GPIOS` names each pin after what
  is plugged in: `ir1` GPIO24 (J4) and `ir2` GPIO17 (J5) drive the camera-head IR LEDs, `laser`
  GPIO12 (J9) the laser diode, `aux3v3` GPIO13 (J10). Software PWM at 1 kHz; all start off.
  `robo output <name> <on|off>` switches one, `robo laser <on|off>` or the web page's Laser button
  the laser.
- **IR LEDs** (`drivers/ir_lights.py`): `IR_LED_OUTPUTS` run at `IR_LED_DUTY` (50%) while the camera
  image is dark; see `HARDWARE.md` §2.
- **PWM:** on the Pi 5, GPIO18/19 are RP1 PWM0 channels 2/3 (`MOTOR_LEFT_PWM_CHANNEL=3`,
  `MOTOR_RIGHT_PWM_CHANNEL=2`).
- **Battery:** voltage, battery % and motor duty compensation work;
  `drivers/ina226.py`'s `current_a`/`power_w` read about 0 because there's no shunt.
