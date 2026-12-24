# New Robot Setup Checklist

**Requirements:** Debian 12 ("Bookworm") aarch64 (Raspberry Pi OS or equivalent), Python 3.11.

Brings this codebase up on a new robot beyond what a fresh OS image provides. For Pi 5/RP1
specifics (PWM channels, I2C overlay, power), see `Documentation/plan-archive/PI5_MIGRATION_PLAN.md`; wiring is in `hardware/HARDWARE.md`.

Follow in order; each step assumes the previous ones are done.

## 1. Networking identity

- Hostname, Tailscale auth: your platform's normal process.
- Copy your own SSH public key to `~/.ssh/authorized_keys` on the new machine for passwordless
  access (`ssh-copy-id`, or manually via `cat pubkey | ssh user@robot-hostname "mkdir -p ~/.ssh && cat >>
  ~/.ssh/authorized_keys"`).
- Clone the public source over HTTPS. Private development checkouts can use an operator-managed
  read-only deploy key; robots do not need repository write access.
- Turn off Wi-Fi power saving. With it on (the Pi OS default), the onboard Broadcom radio can silently stop
  passing traffic while still associated: robot1 went unreachable for an hour on 2026-10-21 with no disconnect
  logged. Set it on the NetworkManager connection so it survives reboots (`preconfigured` on an imager-built
  card; `nmcli -t -f NAME,DEVICE connection show --active` lists it), then reconnect (drops Wi-Fi for a few seconds):
  ```
  sudo nmcli connection modify preconfigured 802-11-wireless.powersave 2   # 2 = disable
  sudo nmcli connection up preconfigured
  /sbin/iwconfig wlan0 | grep Power   # expect: Power Management:off
  ```

## 2. Clone + venv

```
mkdir -p ~/robot/src && cd ~/robot/src
git clone git@github.com:<owner>/robo-software.git robosrc
```

`requirements.txt` is CI-scoped and omits camera/audio/PWM packages needed for real hardware.
Create the Python environment; camera capture is supplied by the native daemon:

```
python3 -m venv --system-site-packages ~/robot/robotenv
sudo apt-get install -y libasound2-dev libcamera-apps
echo 'numpy<2' > /tmp/constraints.txt
~/robot/robotenv/bin/pip install -c /tmp/constraints.txt -r ~/robot/src/robosrc/requirements.txt
~/robot/robotenv/bin/pip install -c /tmp/constraints.txt rpi_hardware_pwm "pyalsaaudio>=0.9"
```

`rpi_hardware_pwm` is the hardware-PWM motor driver, excluded from `requirements.txt` since CI has
no hardware to test it against. `pyalsaaudio>=0.9` (imported as `alsaaudio`) is the mic/speaker
backend (`audio_pipeline.py`'s `AlsaPcmStream`), also excluded from `requirements.txt` for the same
reason -- pip pulls a piwheels-built wheel needing only `libasound2-dev` to compile against. Debian's
own `python3-alsaaudio` apt package is version 0.8.4, whose `PCM()` constructor is positional-only
and doesn't accept the `channels=`/`rate=`/`format=`/`periodsize=`/`device=` keyword arguments this
code uses -- pin `>=0.9` via pip rather than installing that package.

`websockets` (`audio_openai_realtime.py`'s `RealtimeSession`) is needed only when
`AUDIO_INTERFACE = "OPENAI_REALTIME"` (config.py/config_local.py, or env var `AUDIO_INTERFACE`) is
selected -- the default `OPENWAKEWORD` interface never imports it. Also excluded from
`requirements.txt` (not needed by CI), so a missing install first shows up as `ModuleNotFoundError`
on the first Realtime session. Install it alongside the others:

```
~/robot/robotenv/bin/pip install websockets
```

`face_recognition`/`dlib` are **also** excluded from `requirements.txt` and not installed by the
commands above. `vision/facedetect.py` defers the import so their absence doesn't crash the service;
it just silently disables face follow/security-mode face ID. Install them explicitly:

```
sudo apt-get install -y cmake
~/robot/robotenv/bin/pip install dlib==19.24.4 face-recognition==1.3.0
```

No prebuilt aarch64/piwheels wheel exists for either package, so this builds `dlib` from source via
`cmake`: CPU-heavy (all cores, 15-30+ min on a Pi 5). Power the Pi from a supply that can carry a full
4-core load for that long, or build on a workstation and copy the wheel over, or cap `CMAKE_BUILD_PARALLEL_LEVEL`.
Verify with `~/robot/robotenv/bin/python -c 'import face_recognition'` before moving on.

Piper (neural TTS, optional) is also excluded from `requirements.txt` for the same reason
face_recognition is -- see config.py's TTS_ENGINE comment for the latency tradeoff against espeak
(every robot's default) before turning this on. `robot_speech.py` defers its `piper` import the
same way `facedetect.py` defers `face_recognition`, so a robot missing it just can't select
`TTS_ENGINE=PIPER`, nothing else breaks:

```
~/robot/robotenv/bin/pip install piper-tts   # pulls in onnxruntime if requirements.txt didn't
                                              # already (openwakeword needs it too)
mkdir -p ~/robot/src/robosrc/models/piper
curl -sL -o ~/robot/src/robosrc/models/piper/en_US-ryan-low.onnx \
  https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/ryan/low/en_US-ryan-low.onnx
curl -sL -o ~/robot/src/robosrc/models/piper/en_US-ryan-low.onnx.json \
  https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/ryan/low/en_US-ryan-low.onnx.json
sudo apt-get install -y pulseaudio-utils     # provides `paplay`, which _speak_piper() in
                                              # robot_speech.py shells out to for playback --
                                              # section 3's PipeWire packages do not pull this in
```

`en_US-ryan-low` (male, ~63MB) is the lightest English voice in Piper's catalog as of 2026-09-16 --
gitignored, not committed to this repo (third-party, trivially re-downloadable). Set
`TTS_ENGINE = "PIPER"` in `config_local.py` to switch this one robot over; leave it unset everywhere
else. Verify with `~/robot/robotenv/bin/python -c 'from piper import PiperVoice; PiperVoice.load("models/piper/en_US-ryan-low.onnx")'`
run from `~/robot/src/robosrc` -- expect ~10-15s on a Pi 4 CPU, one time. That only confirms the
model loads, not that audio comes out -- also confirm `paplay --version` runs, then trigger a real
`speak()` call (e.g. via wake word) and listen for it.

### Coral USB Edge TPU (optional)

A Coral USB Accelerator runs the person/object detector (`vision/persondetect.py`, security and
halloween) about 11x faster than a Pi 4 CPU. It also finds faces for `vision/facedetect.py` about 5x
faster than dlib HOG, and recognizes them about 70x faster than dlib (`FACE_RECOG_ACCEL`). With
`PERSON_DETECT_ACCEL` / `FACE_DETECT_ACCEL` / `FACE_RECOG_ACCEL = "AUTO"` (the defaults) all three use it
whenever it is plugged in and fall back to the CPU / HOG / dlib otherwise, so a robot without one needs none
of this. The detector models are included in `models/`: Google's SSDs and YOLOX-Tiny under Apache 2.0, YuNet
under MIT (`PERSON_DETECT_MODEL` / `FACE_DETECT_MODEL` pick which run; YOLOX-Tiny and YuNet are the default). The optional
InsightFace-derived Coral recognition model is excluded from public exports while its redistribution
rights remain unconfirmed; recognition uses CPU/dlib when that file is absent. See
[model licensing](../models/README.md).
Google has discontinued the Coral; the driver below is a community build (feranick/libedgetpu) of
the same open-source `libedgetpu`, for bookworm arm64:

```
curl -sL -o /tmp/libedgetpu1-std.deb \
  https://github.com/feranick/libedgetpu/releases/download/16.0TF2.19.1-1/libedgetpu1-std_16.0tf2.19.1-1.bookworm_arm64.deb
sudo apt-get install -y /tmp/libedgetpu1-std.deb   # libedgetpu.so.1 + udev rule giving group plugdev the device
echo 'numpy<2' > /tmp/constraints.txt
~/robot/robotenv/bin/pip install -c /tmp/constraints.txt "ai-edge-litert==2.0.2"
```

- **Keep the pair matched.** That driver is built against TensorFlow 2.19.1, which is what
  `ai-edge-litert` 2.0.2 ships; upgrading either one alone risks a delegate that fails to load.
  `tflite-runtime` 2.14 stays installed because openwakeword still uses it. `persondetect.py` uses
  the Coral only through `ai_edge_litert`; without it, it runs on the CPU.
- **Back up the venv first** (`cp -a ~/robot/robotenv ~/robot/robot-venv-backup-<date>`, service
  stopped). Restoring the backup to `robotenv` puts it back at its original path, so it works
  as-is. See `Documentation/plan-archive/CORAL_PLAN.md` for the rollback steps.
- **An older Google `libedgetpu1-std` 16.0 gets replaced.** Check first with `dpkg -l | grep edgetpu`. If a Google
  package is there (robot1 had one from 2024), this install upgrades it and removes `libedgetpu-dev`, which conflicts.
  Nothing here uses the dev headers. Keep the old `.deb`s (from `/var/cache/apt/archives/`) if you may need to roll
  back. Run the pip line with `--dry-run` first: it should only add `ai-edge-litert` and `backports.strenum`.
- **`-std`, not `-max`.** `-max` clocks the TPU higher and runs it much hotter for a modest gain.
- **Blue USB 3 port.** On a USB 2 port it is about 3x slower. `lsusb -t` shows the Coral (after first
  use, ID `18d1:9302`) at `5000M` when it is right.
- The user running `robot.service` must be in `plugdev` (`id -nG`). The udev rule applies the next
  time the Coral enumerates: re-plug it or reboot after installing.
- Pi 5's default 16K-page kernel is fine for the USB Coral (checked 2026-10-16); the 4K-page
  `kernel=kernel8.img` advice in Pi 5 guides is for the PCIe/M.2 Coral's kernel driver.

**Coral recovery (USB power cycle).** A Coral can hang while still enumerated: every delegate load
then fails (`Coral present but unusable (Failed to load delegate ...)`), and a USB port reset makes it
stop answering altogether. Only cutting its power clears it. When a load or an inference fails, the
vision process runs `sudo -n uhubctl -l <CORAL_USB_POWER_HUB> -a cycle` and loads the Coral again,
at most once per `CORAL_POWER_CYCLE_COOLDOWN_S` (`config.py`, with `CORAL_USB_POWER_CYCLE` and
`CORAL_EXPECTED`). A Pi 4's four USB ports share one power switch, behind the VL805's USB 2 hub
`1-1` (the default hub), so every USB device, the USB audio included, drops for about 3 s. It needs
`uhubctl` and passwordless sudo for it:

```
sudo apt-get install -y uhubctl
echo "$(whoami) ALL=(root) NOPASSWD: /usr/sbin/uhubctl" | sudo tee /etc/sudoers.d/robot-uhubctl
sudo chmod 440 /etc/sudoers.d/robot-uhubctl
sudo visudo -c
```

`sudo uhubctl` lists the hubs that can switch port power; on another board, set
`CORAL_USB_POWER_HUB` in `config_local.py` to the hub whose ports power the Coral. Set
`CORAL_EXPECTED = True` in `config_local.py` on a robot that has a Coral, so a Coral missing from USB
is power-cycled too. Verify with the robot service stopped: `sudo -n uhubctl -l 1-1 -a cycle` must
bring the Coral back as `1a6e:089a` in `lsusb` (its boot ID, without firmware); a Coral that still
shows `18d1:9302` did not lose power. Never use `usbreset` on a hung Coral: it stops answering and
blocks the USB root hub until a reboot.

Verify after the restart: `journalctl --user -u robot.service | grep -E "person detector|face detector|face recognizer"`
should show `backend=coral (Coral detected)` for all three, from the vision process; the detector lines name the
model in use, e.g. `person detector (yolox)` and `face detector (yunet)`. A `-- not using it` warning names the
reason.

**Tracing a Coral hang.** `tools/coral_usb_trace.py` keeps the last 30 s of the Coral's USB traffic (usbmon) in
RAM. When the Coral's traffic stops for 3 s after flowing, it writes that buffer to a dump with the transfers still
outstanding and the kernel stacks of the vision process, then the next 30 s, which include the transfers cancelled
when the vision watchdog kills the process. It runs as root (it loads `usbmon` and reads debugfs); the start and
stop commands are in its header. Its `--gdb` option stops the vision process while gdb loads symbols, long enough
for the vision watchdog to kill a healthy one.

**Enrolling faces.** Enrollment is optional and private. Follow [local face enrollment](FACE_ENROLLMENT.md)
to configure storage, capture photos, and build CPU/Coral enrollment. Never commit enrollment or photos.

## 3. Audio (PipeWire)

Install and enable PipeWire — the mic needs it to resample to the 16000Hz `audio_pipeline.py`
requires; raw ALSA won't resample:

```
sudo apt-get install -y pipewire pipewire-pulse wireplumber pipewire-audio-client-libraries
systemctl --user enable --now pipewire pipewire-pulse wireplumber
```

Restart `robot.service` afterward. Verify: PyAudio's device list should include a `pipewire`
entry, and `is_format_supported(16000, ...)` should return `True` for the default input.

Set mixer levels explicitly rather than trusting the image default:

```
wpctl status                       # find sink/source node IDs under Audio > Sinks/Sources
wpctl set-volume <sink-id> 0.9     # speaker -- keep headroom below 100% on non-PD power, see
                                    # HARDWARE.md section 5 / Documentation/plan-archive/PI5_MIGRATION_PLAN.md section 8
wpctl set-volume <source-id> 1.0   # mic -- unity, do not boost above it
```

Verify end-to-end with a record/playback loop:

```
timeout 1 speaker-test -D default -c 2 -t sine -f 880 -l 1 >/dev/null 2>&1   # beep = start talking
arecord -D default -f S16_LE -r 16000 -c 1 -d 5 /tmp/mictest.wav
aplay -D default /tmp/mictest.wav
```

## 4. Real-time I2C scheduling

The sensor daemon's bus and camera threads (step 7), and the Python i2c process on a robot still on
it (`procs/sched.py`), run `SCHED_FIFO`, which needs `RLIMIT_RTPRIO`.
PipeWire's package installs a PAM rule granting this to the `pipewire` group, but doesn't add your
user to it automatically:

```
sudo usermod -aG pipewire <user>
sudo systemctl restart user@<uid>.service   # group membership needs a fresh session -- a plain
                                              # `systemctl --user restart robot.service` is not enough
```

Verify: `systemctl --user show robot.service -p LimitRTPRIO` should read `95`; the daemon's log says
`rs-bus: cpus=[3] fifo=10`.

## 5. journalctl setup

If `/etc/systemd/journald.conf` has `Storage=volatile`, switch it to persistent so
`journalctl --user` works:

```
sudo sed -i 's/^Storage=volatile/#Storage=volatile/' /etc/systemd/journald.conf
sudo mkdir -p /var/log/journal
sudo systemd-tmpfiles --create --prefix /var/log/journal
sudo journalctl --flush
```

Verify: `sudo journalctl --header | grep 'File path'` should list both a `system.journal` and a
`user-<uid>.journal`, and `journalctl --user -u robot.service` should return real output.

## 6. InfluxDB and Grafana setup

`telemetry_service.py` reads these from `local/robot.env` (see "Robot-private configuration" in step 9):

```
INFLUX_URL=https://influxdb.example.internal:8086
INFLUX_ORG=your-org-name
INFLUX_BUCKET=robot-telemetry
INFLUX_TOKEN=your-influxdb-api-token-here
```

All robots can share one org/bucket/token — points are tagged by hostname.

Restart `robot.service` and check for `[INFO][telemetry_service] telemetry service started` with
no accompanying "disabled" warning.

## 7. Sensor daemon (`robosense`)

Every I2C sensor, the servo board and the camera are read by the native C++ daemon `robosense`
(`robosense/README.md`), not by Python.
Both reference installations use this required daemon; the Python acquisition fallback has been removed.

**Packages** (once):

```
sudo apt-get install -y cmake ninja-build g++ pkg-config libcamera-dev libgtest-dev
~/robot/robotenv/bin/pip install nanobind scikit-build-core msgpack
```

`libcamera-dev` is what lets the daemon own the camera; without it the daemon builds without a camera
and the vision child gets no frames. `libgtest-dev` is only for the test suite.

**Build** (in the source tree; again after every pull that touches `robosense/`):

```
cd ~/robot/src/robosrc
cmake -S robosense -B robosense/build -G Ninja -DPython_EXECUTABLE=$HOME/robot/robotenv/bin/python
cmake --build robosense/build
robosense/build/robosense_tests     # fake buses only: safe beside a running robot
```

This builds the daemon (`robosense/build/robosense`) and the Python module `robosense_py`
(`robosense/build/python`), which `robot.service` puts on `PYTHONPATH`.

**Per-robot config.** The daemon reads `local/robosense.toml` in the repo (step 9), started from a copy of
`robosense/config/pi5-example.toml` or `pi4-example.toml`. It holds the settings the
daemon uses in place of `config.py`'s constants: I2C bus and addresses, the IMU interrupt line, axis
map, rate and tilt reference, the floor sensors' and the 8x8's XSHUT lines (the 8x8's line polarity,
`xshut_reset_high`, depends on its board), encoder signs, servo board, camera model and frame duration,
and the CPU core and `SCHED_FIFO` priority of the bus and camera threads. A key the file leaves out takes
the daemon's default (`robosense/core/config.hpp`), which holds what every robot shares: the battery
charge curve, encoder ticks per revolution and drive wheel diameter among them. Check
it with `robosense/build/robosense --check-config FILE`. libcamera can stop delivering frames without
an error; the daemon then restarts the camera once no frame has arrived for `camera.stall_sec`
(default 2 s), logging `camera stalled` and `camera restarted after stall`, and `--stats` counts the
restarts as `camera.stalls`.

```
mkdir -p ~/robot/src/robosrc/local
cp ~/robot/src/robosrc/robosense/config/<example>.toml ~/robot/src/robosrc/local/robosense.toml
```

**Permissions.** The daemon runs as the same user as `robot.service` and needs the `i2c`
(`/dev/i2c-1`), `gpio` (`/dev/gpiochip*`: XSHUT lines, the IMU interrupt), `video` (the camera) and
`pipewire` (`SCHED_FIFO`, step 4) groups:

```
sudo usermod -aG i2c,gpio,video,pipewire <user>
```

The bus thread is pinned to core 3, which `isolcpus=3` in `/boot/firmware/cmdline.txt` keeps free
(`hardware/HARDWARE.md`). Add exactly `isolcpus=3` to that single line; do not add `nohz_full` or
`rcu_nocbs`, because the stock kernel ignores both. It takes effect after a reboot; confirm with
`cat /sys/devices/system/cpu/isolated`, which should print `3`.

**Unit.** `robosense.service` is `PartOf=robot.service`, and `robot.service` (step 8) `Wants=` it and
starts after it, so the daemon starts, restarts and stops with the robot service; it is not enabled
on its own:

```
ln -sf ~/robot/src/robosrc/robosense/systemd/robosense.service ~/.config/systemd/user/
systemctl --user daemon-reload
```

**Verify** (after step 8):

- `journalctl --user -u robosense.service` shows `rs-bus: cpus=[3] fifo=10`, `rs-camera: cpus=[2]
  fifo=5`, `camera: ov9281 1280x800 ...` (640x400 on a Pi 4), `distance_array: VL53L5CX at 0x32 ...` and both
  `proximity left/right: VL53L4CD at 0x30/0x31`; a `SCHED_FIFO ... not applied` warning means the
  `pipewire` group is missing.
- `journalctl --user -u robot.service` shows `sensors from the robosense daemon`
  and `vision process: sensor slot -> robosense:robosense`.
- `robosense/build/robosense --stats` (safe beside the running daemon) shows the IMU at ~225 Hz, the
  encoder at 50 Hz, the floor pair at 20 Hz and the 8x8 at 5 Hz.

The Python acquisition fallback and backend switches have been removed. Rollback requires
reverting the code to a prior revision while preserving local calibration and enrollment.

## 8. `robot.service`

Tracked in the repo root as `robot.service`. Its `ExecStart` and `PYTHONPATH` paths use the systemd user home specifier `%h`
and `~/robot/...` under your home directory — edit them first if your username or layout differs. It pulls in
`robosense.service` (step 7) and puts `robosense_py` on `PYTHONPATH`; it is a copy, so copy it again
after it changes in the repo.

```
mkdir -p ~/.config/systemd/user
ln -sf ~/robot/src/robosrc/robot.service ~/.config/systemd/user/robot.service
sudo loginctl enable-linger $(whoami)
systemctl --user daemon-reload
systemctl --user enable robot.service
```

### ntfy alerts

Each robot posts to one ntfy topic (server `NTFY_SERVER` in `config.py`), named after the robot:
security alerts and hardware fault alerts both go there, told apart by their title and tags. The topic,
and an access token if the server needs one, live in `local/robot.env` (step 9), which `robot.service` and
`hw-alerts.service` both read:

```
printf 'NTFY_TOPIC=%s\nNTFY_TOKEN=%s\n' "$(hostname)-$(openssl rand -hex 12)" '<token, or leave empty>' \
  >> ~/robot/src/robosrc/local/robot.env
```

Subscribe to the topic in the ntfy phone app. On the public `ntfy.sh` server anyone who knows the topic
can read it, hence the long random suffix. Restart `robot.service` and `hw-alerts.service` after
changing `robot.env`.

**Security alerts.** `robo security` posts each alert's picture (`tools/security_alert_hook.sh`);
dog-only alerts and alerts where every face in view is recognised are not sent.

**Hardware fault alerts.** `hw-alerts.service` (`tools/hw_alerts.py`) follows the journal of the robot
service, the robosense daemon and the kernel, and posts every hardware fault: sensor read errors,
stalls and bring-up failures, the video feed, the Coral, motor driver faults, crashed or abandoned
child processes, a draining battery (`battery low` at `BATTERY_RETURN_HOME_PCT`, `battery critical` at
`BATTERY_SHUTDOWN_PERCENT`, whether or not those actions are on, each once until the pack is charged), and I2C, USB and undervoltage errors. Auto-heal attempts (camera or floor-sensor
restart, Coral USB power cycle, child restart) and recoveries are posted as their own alerts. Each fault
alerts once per episode: the first occurrence goes out at once and repeats are counted, not sent. A fault
still repeating after `HW_ALERT_REMIND_S` (environment, default 21600 s) is sent again with the count. An
episode with no occurrence for `HW_ALERT_QUIET_S` (default 1800 s) ends, with a "cleared" alert if it
repeated. Sensor, I2C, USB and video-feed errors are held, logged but not sent, for
`HW_ALERT_SETTLE_S` (default 120 s) after the robot or robosense service starts, stops or restarts, and at
boot, and for 30 s after a Coral USB power cycle. One still happening when the window closes alerts as
usual. A sensor that failed to come up, motor driver faults, undervoltage and Coral faults are never held.
It runs on its own, so it also reports a robot service that crashed.
The user needs the `adm` group (Raspberry Pi OS default) to read the kernel and both services'
journals.

```
ln -sf ~/robot/src/robosrc/hw-alerts.service ~/.config/systemd/user/hw-alerts.service
systemctl --user daemon-reload
systemctl --user enable --now hw-alerts.service
~/robot/robotenv/bin/python ~/robot/src/robosrc/tools/hw_alerts.py --test
```

The last line sends a test alert. `journalctl --user -u hw-alerts.service` shows `watching the journal
for hardware faults` and each alert; without a topic, alerts are only logged there.

## 9. Per-machine config differences

Hardware differences (camera model, GPIO chip, motor PWM channels, which sensors are wired) go in
`local/config_local.py` (template `robot-configs/config_local.py.example`). Verify every
value against real hardware (`i2cdetect`, `pinctrl`, `gpioinfo`, raw `i2cget`/`i2cset`) before
setting it.

**Robot-private configuration.** Everything private to one robot lives in the repo's `local/` folder, which git
ignores:

| File | Read by |
|---|---|
| `local/config_local.py` | `config.py`, last, so it overrides any constant |
| `local/robosense.toml` | the robosense daemon (`robosense.service`) |
| `local/robot.env` | `robot.service` and `hw-alerts.service` (`EnvironmentFile=`), and `telemetry_service.py`: secrets and service environment (`OPENAI_API_KEY`, `NTFY_TOPIC`, `INFLUX_*`, `AUDIO_INTERFACE`, ...) |

`robot.env` is `KEY=value` lines; `chmod 600` it. Restart `robot.service` (and `hw-alerts.service` for the ntfy
settings) after changing it.

## 10. Boot config

Track `/boot/firmware/config.txt` as `robot-configs/boot_config.<hostname>.txt` once stable
(see `robot-configs/boot_config.pi4-example.txt`/`robot-configs/boot_config.pi5-example.txt`). Re-validate any
cold-boot GPIO backstop line on the new board across 2-3 real power cycles (it does not carry over
between SoC/bootloader generations).

### `cmdline.txt`: reserve core 3 for the sensors

Core 3 belongs to the sensor daemon's bus thread (step 7); the robot service keeps everything else on
cores 0-2 (`PROC_MAIN_CPUS`, `PROC_WORKER_CPUS`). `isolcpus=3` is what stops the kernel scheduler putting
anything else there. Start from `robot-configs/cmdline.pi5-example.txt` (or `pi4-example`) and keep this
machine's own `root=PARTUUID=`. The file must stay a single line. Reboot, then check:

```bash
cat /sys/devices/system/cpu/isolated    # 3
```

Do not add `nohz_full` or `rcu_nocbs`: the stock kernels ignore both. `robot.service` logs a warning at
startup if core 3 is not isolated.

### Pi 4 with the custom motor PCB

Hold the PCB's four switched outputs (`hardware/custom-hat-pcb.md`) low from the earliest firmware stage, so the IR
LEDs, laser and aux 3.3 V stay off until `robot.service` takes them over:

```
# Custom PCB switched outputs (IR LEDs ir1 GPIO24 / ir2 GPIO17, laser GPIO12, aux3v3 GPIO13): driven low (off)
# from the earliest firmware stage, so nothing switches on while the robot service starts.
gpio=12,13,17,24=op,dl
```

SPI0 only for the optional PMW3901 optical flow board, and only with its chip select moved off the native pins:
`dtoverlay=spi0-1cs,cs0_pin=27` (CS on GPIO27, pin 13), with `dtparam=spi=off` kept. Never `dtparam=spi=on` or a
bare `dtoverlay=spi0-1cs`: both drive GPIO8, the PCB's right motor EN (`MOTOR_RIGHT_EN_GPIO`), as a chip select, and
`dtparam=spi=on` also takes GPIO7, the IMU interrupt. The sensor is then switched in the robosense TOML
(`[optical_flow] enable`; `Documentation/OPTICAL_FLOW_PLAN.md`). Without the board, leave SPI0 off.

## 11. Boot-up audio cue (cron, not `robot.service`)

Separate from `robot.service`'s own startup — a plain user crontab `@reboot` line makes the robot
announce itself as soon as it powers on, independent of whether `robotmain.py` has finished
initializing yet:

```
crontab -e
```

Add:

```
@reboot espeak -a 120 "Booting Up" &
```

The trailing `&` matters — cron runs `@reboot` jobs before the desktop/audio session is fully up,
and an unbackgrounded job can block the rest of the user's crontab from firing if `espeak`/PipeWire
isn't ready yet. Verify with `crontab -l` and a real power cycle (not just `sudo reboot` if that's
not how the robot is normally power-cycled) — listen for "Booting Up" shortly after boot.

Only the `espeak "Booting Up"` line is the convention; older robots carry dead `@reboot` debug and
pre-`robot.service` entries that should not be copied.

## Wake-word model files

The classifiers in `owwmodels/` are used by default; they are licensed CC BY-NC-SA 4.0 (non-commercial,
see [classifier notes](../owwmodels/README.md)). To use classifiers from another folder instead, add this
line to `local/robot.env`:

```
ROBO_WAKEWORD_MODEL_DIR=~/robot/wakeword-models
```

OpenAI Realtime needs `rowbow.tflite`; OpenWakeWord command mode needs all names in
`VOICE_WAKEWORD_MODELS` from `voice_command_catalog.py`. Restart `robot.service` after changing its
environment. If required files are missing the listener
is disabled with a warning; CLI/FIFO and web controls still work. The override selects files and
does not grant rights to use or redistribute them. See [classifier notes](../owwmodels/README.md)
and [third-party notices](../THIRD_PARTY_NOTICES.md).
