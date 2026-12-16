# Robo Motor / Power HAT

A Raspberry Pi HAT-format board, used on every robot (Pi 4 and Pi 5). It carries the two motor drivers, the battery-voltage monitor,
four switched outputs (2 fans, aux 5 V, aux 3.3 V) and a Qwiic port. It plugs straight onto the Pi's 40-pin header, and a full-size HAT
can stack on top of it. Pin assignments come from `HARDWARE.md` §1, §2 and §6.

**Schematic style:** every signal is drawn as a wire (one name label per net); power and ground use
power symbols (`GND`, `BAT_IN`, `+5V_EXT`, `+3V3`, `PI_3V3`) with PWR_FLAGs for ERC.

**KiCad project:** `pcb/` in the separate **`robo-hardware` repository** — schematic
`robo_motor_pcb.kicad_sch`, PDF `robo_motor_pcb.pdf`, and board `robo_motor_pcb.kicad_pcb`.
Custom symbols and footprints are local to that hardware project (`pcb/robo.kicad_sym`, `pcb/robo.pretty`). If
this doc and the KiCad files disagree, update both.

## Form factor and stack-up

- **Board:** 65 × 56.5 mm with R3 corners. It has 4 × M2.5 holes (2.75 mm drill, 6.2 mm keep-out)
  at (3.5, 3.5), (61.5, 3.5), (3.5, 52.5) and (61.5, 52.5) mm, which match the Pi standoffs. This
  follows the Raspberry Pi HAT mechanical drawing and KiCad's `RaspberryPi-HAT` template.
- **J40 — 2×20 through-hole stacking header** (one part, e.g. Adafruit 2223/1979 or Samtec ESQ-120, fitted from the bottom): the **female body is on the bottom** and plugs onto the Pi. Its
  long pins come through as **male pins on top** for the next HAT. Pin 1 is at (8.37, 4.77) mm (inner
  row); pin 2 (5V) is on the edge row.

```text
full-size HAT   (plugs onto J40's male pins, ~8.5 mm above this board)
   ▲
this board      top side: every part <= ~7 mm tall
   ▲  J40 stacking header (female body on the bottom)
   ▲  16 mm board-to-board with the Active Cooler (add a 2x20 riser if the header is shorter)
Raspberry Pi 5  (powered by its own USB-C from the external 5V regulator)
```

- **Height budget:** the HAT above leaves about 7 mm on our top side. That's why the connectors
  are all right-angle and the bulk caps are low-profile SMD parts.
- **Carriers:** A1 and A2 are **soldered flush**, with the header's plastic spacer removed (about
  3–4 mm tall).
- **Bottom side:** only J40. Trim the through-hole tails to about 2 mm, because the Active Cooler
  sits below.
- **Not a formal HAT+:** there's no ID EEPROM. ID_SD/ID_SC (pins 27/28) are left unconnected, as
  the spec requires. There are no camera or display flex slots, which the spec allows.

## Power

```text
BAT+ ─► J2 (XT30) ─► BAT_IN ─┬─► A1 / A2 VIN (motor drivers)
                             ├─► C2, C6 (100uF bulk), C3
                             └─► U1 INA226 VBUS + IN+/IN- (voltage only)
BAT− ─► J2 ─► GND

ext 5V regulator ─► Pi 5 USB-C
                 └─► J1 ─► +5V_EXT ─┬─► J4 FAN1, J5 FAN2, J9 AUX5V   (pin 1; pin 2 switched by Q1/Q2)
                                    └─► U2 AMS1117-3.3 ─► +3V3 ─┬─► U1 INA226 VS
                                                                ├─► J8 Qwiic 3.3V
                                                                └─► J10 AUX3V3 (pin 1; pin 2 switched by Q2)
```

| Rail | Source | Loads | Current |
|---|---|---|---|
| BAT_IN | Battery via J2 (no fuse, no shunt) | A1/A2 VIN, C2/C6/C3, U1 sense | ~3.4 A continuous, 5 A peak (2 motors) |
| +5V_EXT | External 5V regulator via J1 | J4, J5 fans, J9 aux, U2 | ~0.4 A fans + aux load + U2 |
| +3V3 | U2 AMS1117-3.3, on this board | U1, Qwiic devices on J8, J10 aux | U1 < 1 mA; keep Qwiic + J10 well under U2's 1 A (heat: (5 − 3.3) V × I) |
| PI_3V3 | Header pins 1/17 (the Pi's rail) | R1–R4 pull-ups only | µA |
| PI_5V | Header pins 2/4 | not used (no-connect) | — |

- **Separate rails:** the board's +5V_EXT and +3V3 are **not** tied to the header's PI_5V or
  PI_3V3. The Pi powers itself through USB-C.
- **No shunt:** U1 is wired with IN+ = IN− = BAT_IN, so it measures **battery voltage only**.
  Current reads about 0.
- **Software impact:** `drivers/ina226.py`'s `current_a`/`power_w` become meaningless, and
  `BATTERY_SHUNT_OHMS` no longer matters. Battery voltage, battery % and the motor duty
  compensation are unaffected.
- **Reverse protection:** each carrier has its own reverse-voltage MOSFET, but U1, C2, C3 and C6 do
  not. J2 is a keyed XT30: **pad 1 = BAT−, pad 2 = BAT+**, which matches the footprint's +/−
  silkscreen.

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

- **EN on GPIO4 / GPIO8.**
  - The carrier's EN is **active-low**, with a 100 kΩ pull-down, so the driver is enabled by
    default. Driving EN high puts the outputs in high-Z, which lets the motor coast.
  - The Pi's own ~50 kΩ pull-up only gets EN to about 2.2 V. So R1/R2 (10 kΩ to Pi 3V3) hold EN
    at about 3.0 V, which keeps the drivers **off** until software drives EN low.
  - `gpio=4,8=op,dh` in the boot config would also hold them high through the firmware stage; R1/R2
    already do, so robot2's boot config doesn't set it.
  - If the Pi has no power while the battery is connected, EN falls low. But PWM is pulled low on
    the carrier too, so the motors brake rather than drive.
- **~FAULT on GPIO25 / GPIO26.** It's open-drain and floating on the carrier, so R3/R4 pull it up to
  the Pi's 3V3. It goes low on over-current or over-temperature.
- **PWM** has a 100 kΩ pull-down on the carrier, so a floating PWM line brakes rather than drives.
- **Switch enables on GPIO24 / 17 / 12 / 13.** These leave free SPI (GPIO9–11), the HAT ID pins
  (GPIO0/1), the UART (14/15) and **GPIO22/23** — the second I²C bus that works on both Pis
  (`dtoverlay=i2c6,pins_22_23` on a Pi 4, `dtoverlay=i2c3-pi5,pins_22_23` on a Pi 5). GPIO17's
  Pi 4 cold-boot glitch (`HARDWARE.md` §2) can at worst blip FAN2 at power-up. GPIO12/13's fault
  was specific to robot1's own Pi 4 board.

## Parts

| Ref | Part | Footprint | Notes |
|---|---|---|---|
| A1, A2 | Pololu #2961 MAX14870 carrier | `robot1:Pololu_MAX14870_Carrier` | Two 1×5 rows 12.7 mm apart (**verify on the part**). Left 1 PWM, 2 DIR, 3 ~FAULT, 4 ~EN, 5 GND; right 6 VM (NC), 7 M1, 8 M2, 9 VIN, 10 GND. 1.7 A continuous / 2.5 A peak. Soldered flush |
| U1 | INA226 @ 0x41 (A0 = VS, A1 = GND) | MSOP-10 | Bus voltage only |
| U2 | AMS1117-3.3 | SOT-223 | 1 GND, 2 VOUT (tab), 3 VIN |
| C2, C6 | 100 µF 25 V aluminium, 8 × 6.2 mm (Panasonic EEE-FK1E101AP) | `CP_Elec_8x6.2` | Bulk cap at each driver's VIN, 6.2 mm tall |
| C3 | 100 nF 50 V | 0805 | BAT_IN decoupling |
| C1 | 100 nF | 0805 | U1 VS decoupling |
| C4 | 10 µF 16 V ceramic | 1206 | U2 input |
| C5 | 22 µF 10 V tantalum | 3528 | U2 output. The AMS1117 needs ESR for stability, so don't swap in a ceramic. Pad 1 is + |
| R1–R4 | 10 kΩ | 0805 | EN / ~FAULT pull-ups to Pi 3V3 |
| R9, R10 | 4.7 kΩ, **DNP** | 0805 | Optional I²C pull-ups (SDA/SCL) to PI_3V3, next to U1/J8. Not fitted by default — the Pi already has 1.8 kΩ on GPIO2/3; fit only if a long Qwiic chain needs stronger pull-ups |
| Q1, Q2 | Dual N-channel MOSFET, logic-level | SOIC-8 | Standard dual SO-8 pinout (1 S1, 2 G1, 3 S2, 4 G2, 5–6 D2, 7–8 D1), preferred onsemi NTMD6N02R2G; alternates Diodes DMN2041LSD-13, AOS AO4800B, or any part whose RDS(on) is rated at V_GS = 2.5 V (AO4800 and FDS6898A are obsolete). Q1 = FAN1/FAN2, Q2 = AUX5V/AUX3V3 |
| R5–R8 | 100 kΩ | 0805 | Gate pull-downs: switches stay **off** while the Pi boots or is unplugged |
| D1–D4 | SS14 Schottky (or B140 / 1N5819 in SMA) | SMA (DO-214AC) | Flyback, from each switched output (anode) to its supply (cathode) |

## Connectors

| Ref | Part | Pins | Purpose |
|---|---|---|---|
| J2 | AMASS XT30PW-M, right-angle male | 1 BAT−, 2 BAT+ | Battery in (right edge) |
| J1 | Molex KK 254 right-angle 22-05-3021 | 1 +5V, 2 GND | 5V in from the external regulator (left edge) |
| J4, J5 | Molex KK 254 right-angle 22-05-3021 | 1 +5V, 2 switched GND | Case fans, switched by Q1 (bottom edge) |
| J6, J7 | Molex KK 254 right-angle 22-05-3021 | 1 M1, 2 M2 | Left / right motor (left edge) |
| J9 | Molex KK 254 right-angle 22-05-3021 | 1 +5V, 2 switched GND | Aux 5 V on/off output, Q2 (bottom edge) |
| J10 | Molex KK 254 right-angle 22-05-3021 | 1 +3V3, 2 switched GND | Aux 3.3 V on/off output, Q2 (bottom edge) |
| J8 | JST SH 4-pin SM04B-SRSS-TB (Qwiic) | 1 GND, 2 3.3V, 3 SDA, 4 SCL | I²C expansion, powered from on-board +3V3 (right edge) |
| J40 | 2×20 stacking header (`PinSocket_2x20`, bottom) | Pi pinout | Pi below, HAT above |

- **Right-angle KK 254 footprint:** `robot1:Molex_KK-254_22-05-3021_1x02_P2.54mm_Horizontal` is
  custom. Its pads come from KiCad's vertical KK footprint. The body is about 6.4 mm tall
  (distributor data), and the outline is approximate, so **verify it against the Molex drawing**.
- **KK mating parts:** housing 22-01-3027 with 08-50-0160 tin crimps (22–30 AWG), about 4 A per contact.
- **Qwiic pull-ups:** I²C is pulled up by the Pi's own 1.8 kΩ resistors (R9/R10 footprints are there, DNP). Qwiic boards often add
  their own, which is fine at this bus length.
- **Back-powering:** a Qwiic device runs from this board's +3V3. If the Pi is off while the 5V
  supply is on, the device can back-power the Pi's I²C lines through their pull-ups. The same
  trade-off was already accepted for U1.

## Board layout

- **Top edge:** J40, with R1–R4 just below it near the EN/FAULT header pins, and Q1 (fan switch)
  plus R5/R6 at the top-left.
- **Middle:** A1 and A2 side by side, rotated so the control row (pins 1–5) faces the header and
  the power row (VM/M1/M2/VIN/GND) faces down. C2 and C6 sit under each power row.
- **Bottom edge: all four switched outputs** — J4, J5, J9, J10 — with the flyback diodes D1–D4
  (2 × 2) and Q2 + R7/R8 just above them. Left edge: J1 (5V in) and the motor connectors J6/J7,
  with U2/C4/C5 in the bottom-left. Right edge: J2 (XT30) and J8 (Qwiic) next to U1/C1.
- **Camera flex slot:** a closed 5 × 16 mm slot (rounded ends) at x 49.4–54.4, y 38.5–54.5 mm,
  centred between the Pi 5's two CAM/DISP connectors (approx. x 47.3–50.3 and 53.5–56.5,
  y 40–55.4 mm, scaled from the Pi 5 mechanical drawing — **check against a real board**). Both
  camera cables pass through it; thread them through before plugging into the Pi. Silkscreen "CAM".
- **Stack-up: 4 layers.** F.Cu = signals, In1.Cu "GND" = solid GND plane, In2.Cu "PWR" = **split
  power plane**, B.Cu = signals. In2 regions (HAT mm): **+3V3** = top band (y < 18.5; U1, C1, C5, J8,
  U2 tab); **BAT_IN** = middle/right (A1/A2 VIN, C2/C3/C6, J2 +); **+5V_EXT** = left strip + bottom
  band (J1, U2 in, C4, fan/aux pin 1s, D1–D3). Zones: 0.3 mm clearance, thermal reliefs (0.5 mm
  spokes). J10/D4 (+3V3, inside the 5 V region) are fed by a 0.8 mm track from the 3V3 region.
  If ordering with 0.5 oz inner copper, consider solid (no-relief) connections on J2 and the
  drivers' VIN pads.
- **Net classes:**

  | Class | Nets | Track | Clearance | Via | Rating (1 oz outer, IPC-2221, 10 °C rise) |
  |---|---|---|---|---|---|
  | Power | `BAT_IN` | 2.0 mm | 0.15 mm | 1.0 / 0.5 mm | ~3.5 A (plus the In2 plane) |
  | Motor | `MOT_*_A/B` | 1.0 mm | 0.2 mm | 0.8 / 0.4 mm | ~2.4 A |
  | Switched | `*_SW`, `+5V_EXT`, `+3V3` | 0.8 mm | 0.15 mm | 0.8 / 0.4 mm | ~2 A (requirement: ≥ 1 A) |
  | Default | everything else | 0.2 mm | 0.15 mm | 0.6 / 0.3 mm | signals |

  Clearances are 0.15 mm so the classes can reach U1's 0.5 mm-pitch MSOP pins. Neck wide tracks
  down at small pads such as U1's VS/VBUS. Order the board as 4-layer, 1.6 mm, 1 oz outer.
- **Routing:** all power nets at class width (motor 1.0 mm, switched/5V/3V3 0.8 mm with short
  0.6 mm necks, BAT_IN through the In2 region). U1's fine-pitch power pins use 0.2–0.25 mm tracks
  (µA-level). Vias are 0.6/0.3 mm for signals, 5V and 3V3, and 1.0/0.5 mm for BAT_IN.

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
