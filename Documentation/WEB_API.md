# Web API

HTTP endpoints served by the robot's web UI, `web/server.py` (`MjpegStreamServer`; the page is
`web/static/index.html`), on port `VIDEO_STREAM_PORT` (8080): `http://robot-hostname:8080/`. Everything is `GET`. JSON replies carry
`Cache-Control: no-cache, no-store`. Unknown paths return 404.

Commands are not executed here: they are written as tokens to the command FIFO, the same path `robo`
uses (README §3.3), so `{"ok": true}` means "token queued", not "action done". Robot-side checks (idle
gate, manual-map gate) in `robotmain.py` are the authoritative ones; the checks below are conveniences.

When adding or changing an endpoint, update this file.

## Page, video and map

| Endpoint | Returns |
|---|---|
| `/`, `/index.html` | The control page (HTML). |
| `/stream` | MJPEG stream (`multipart/x-mixed-replace; boundary=frame`) at `VIDEO_STREAM_FPS`. One long-lived connection. Orange boxes are person/dog detections at the shared score bar (`DETECT_MIN_SCORES`), the same ones every behavior acts on; thin grey "? 0.42" boxes are people under the bar (search hints only); yellow boxes are faces. |
| `/snapshot.jpg` | One JPEG of the frame `/stream` would send now; 503 before the first frame. |
| `/map` | The occupancy map PNG (`maps/latest_map.png`), read from disk per request; 404 if none. |
| `/map.json` | Map metadata, below; `{"ok": false, "reason": "no map saved yet"}` if none. |

Web JPEGs default to `VIDEO_STREAM_MAX_WIDTH=640` and `VIDEO_STREAM_JPEG_QUALITY=75`
(operator-verified). Aspect ratio is preserved and smaller frames are not upscaled: the 1280x800
OV9281 view streams at 640x400. These settings apply after annotations and affect `/stream` and
`/snapshot.jpg`; camera capture, detector inputs and calibration retain their configured resolution.
Both settings accept same-named environment overrides or `config_local.py` overrides. Set maximum
width to 0 for native-size streaming; JPEG quality is clamped to 1–100. Service environment overrides
belong in `local/robot.env`, and changing these settings requires a service restart.

In the operator trial, frames fell from roughly 170 KB to 7.5 KB at 8 fps and the operator confirmed
the interface was responsive. Sizes depend on the scene. The compact stream is enabled by default;
motion keepalive and safety timeouts are unchanged (PRF-4, CFG-1, SAF-11).

`/map.json` (synthetic example):

```json
{"ok": true, "width_cm": 1400, "height_cm": 1600, "cell_cm": 5, "cols": 280, "rows": 320,
 "origin_col": 100, "origin_row": 100,
 "pose": {"x_cm": 50.0, "y_cm": -25.0, "theta_deg": 90.0},
 "tags": [{"tag_id": 5, "x_cm": 100.0, "y_cm": 0.0, "theta_deg": 180.0, "quality": 0.013, "ts": 1700000000.0}],
 "format_version": 2, "timestamp": 1700000000}
```

## Status reads

No FIFO writes, no motion.

### `/imu` (polled by the page every 200 ms)

```json
{"ok": true, "heading_deg": 0.0, "total_deg": -0.0,
 "tip_state": "upright", "tilt_deg": 5.05, "tip_ok": true,
 "state": 0, "state_name": "IDLE", "jog_ok": true, "keepalive_ms": 150,
 "floor_ok": true,
 "floor": {"left":  {"distance_cm": 22.9, "valid": true, "state": "ok"},
           "right": {"distance_cm": 21.6, "valid": true, "state": "ok"}},
 "battery_ok": true,
 "battery": {"voltage_v": 13.24, "voltage_raw_v": 13.14, "current_a": 0.0002, "power_w": 0.002,
             "percent": 95.5},
 "sensors": {"L": true, "R": true, "ENC": true, "IMU": true, "8x8": true, "SRV": true}}
```

- `heading_deg` is 0-360 with **clockwise positive** (negated from the IMU's CCW-positive heading, for
  display only); `total_deg` is unwrapped.
- `tip_state`: `upright` / `tilted` / `inverted` / `unknown` (report-only, gates nothing).
- `floor` is the two downward VL53L4CD floor sensors; `state` is `ok` / `cliff` / `obstacle` / `unknown`
  (`drivers/hazard.classify_sensor_states`). `floor_ok` is false when the data is older than
  `WEB_HAZARD_STALE_SEC`.
- `battery_ok` is false with no battery monitor or data older than `BATTERY_STALE_SEC`.
- `sensors`: whether each sensor device works (`NativeSensorHubProxy.sensor_status`): the floor pair (`L`, `R`),
  encoders, IMU and 8x8 while their data is newer than `WEB_HAZARD_STALE_SEC` and not a failed read (a floor
  sensor's out-of-range reading still counts as working), and the servo board (`SRV`) while the daemon has it up.
  `FLOW`, the PMW3901 optical flow sensor, is listed only when the robot's robosense TOML enables it, and works
  while the daemon has it up and its samples are fresh. `robo get-status` prints it as
  `Sensors:  L: OK, R: OK, ENC: OK, IMU: OK, 8x8: OK, SRV: OK` (`FAIL` for a failed one). The web page shows the same
  map on its Sensors row.
- `flow` (only when the robosense TOML enables the optical flow sensor): `used` (the pose's travel comes from flow
  right now), `for_travel` (`OPTICAL_FLOW_ODOMETRY`), `squal` (the newest sample's surface quality, `null` with no
  sample newer than `WEB_HAZARD_STALE_SEC`) `min_squal` (`OPTICAL_FLOW_MIN_SQUAL`: flow stops below it) and `resume_squal` (`OPTICAL_FLOW_RESUME_SQUAL`: flow
  resumes at it). The web page shows
  `FLOW, SQUAL n` from it.
- `jog_ok`: whether the jog pads are enabled (idle or manual map, `robot_jog.jog_allowed`).
- With no IMU sample: `{"ok": false, "heading_deg": 0.0, "tip_state": "unknown", "tilt_deg": 0.0, ...}`
  plus the same state/floor/battery fields.

### `/status` (video status overlay, polled every 2 s while the overlay is on)

```json
{"cpu_percent": 72.1,
 "cpu": {"temp_c": 54.0, "throttled_raw": 0, "under_voltage_now": false, "freq_capped_now": false,
         "throttled_now": false, "temp_limit_now": false, "under_voltage_occurred": false,
         "freq_capped_occurred": false, "throttled_occurred": false, "temp_limit_occurred": false},
 "ram_percent": 14.6,
 "coral": {"on": true, "present": true, "person": "coral", "face": "coral"}}
```

- `cpu_percent`: all-core busy % from `/proc/stat` over the last >= 1 s (`cpu_usage.py`); `null` on
  the very first request after a restart.
- `cpu`: same as `/cpu`.
- `ram_percent`: used % from `MemAvailable` (`mem_health.py`).
- `coral.on`: the person or face detector in the vision process runs on the Coral; `present`: a Coral
  is enumerated on USB; `person` (`coral`/`cpu`) and `face` (`coral`/`hog`) are the backends the
  vision child published (`null` before it publishes).

### Others

| Endpoint | Returns |
|---|---|
| `/cpu` | `{"ok", "temp_c", "throttled_raw", "*_now", "*_occurred"}` (`cpu_health.get_cpu_status`); `ok` is false with no temperature. |
| `/imu/accel` | IMU axis-map check: `{"ok", "ax_raw", "ay_raw", "az_raw", "ax_g", "ay_g", "az_g", "fx", "fy", "fz", "tilt_deg", "tip_state", "tip_ok", "axis_map": {"forward", "left", "up"}}`; `{"ok": false}` with no IMU. |
| `/volume` | `{"ok", "volume"}` (0-100, read from the mixer). |
| `/listen` | `{"ok", "listening"}`: whether the wake-word listener is scoring the mic. |
| `/map/list` | `{"ok": true, "maps": [...]}`, the saved map names. |
| `/overlay/state` | `{"on"}`: 8x8 ToF overlay on the video. |
| `/focus` | `{"ok", "focus", "ts"}`: lens sharpness of the latest frame (variance of the Laplacian over the middle half; higher is sharper, only comparable on an unchanged scene) and its capture time. |
| `/laser/state` | `{"present", "on"}`: the `laser` power output; `present` is false on a robot without one. |

## Commands

All return `{"ok": bool}` unless noted. Behavior starts send `WAKEUP` and then the token, as `robo` does.

| Endpoint | FIFO token / effect |
|---|---|
| `/stop` | `STOP`. No checks, ever. |
| `/imu/reset` | `IMU_RESET` (zero heading). |
| `/imu/recal` | `IMU_RECAL`. |
| `/volume/set?value=N` | `VOLUME N`, N in 0-100; otherwise `{"ok": false, "reason": "bad_value"}`. |
| `/listen/set?on=1\|0` | `LISTEN ON` / `LISTEN OFF` (the Mic button); otherwise `{"ok": false, "reason": "bad_value"}`. |
| `/relocalize` | `RELOCALIZE`. |
| `/map/start` | `MAP`. |
| `/explore/start` | `EXPLORE`. |
| `/scan/start` | `SCAN` (patrol the saved map; with no map, explore first). |
| `/security/start` | `SECURITY` (patrol the saved map, facing and alerting on people; with no map, explore first). |
| `/manual-map/start` | `MANUAL_MAP` (drive with the jog pads; STOP ends it). |
| `/halloween/start` | `HALLOWEEN`. |
| `/follow-me/start` | `FOLLOW_ME` (follow the person in view; STOP ends it). |
| `/come-here/start` | `COME_HERE` (find a person, drive to them, stop). |
| `/dock/start` | `DOCK` (go to the dock on the map, then dock; STOP ends it). |
| `/scan360` | `SCAN360`, manual map only; otherwise `{"ok": false, "reason": "not_manual_map"}`. |
| `/map/clear` | `MAP_CLEAR`: archive the current map, start an empty one. |
| `/map/save?name=X` | `MAP_SAVE X`. |
| `/map/load?name=X` | `MAP_LOAD X`. |
| `/jog/drive?dir=D` | `JOG D`, D in `fwd` `rev` `cw` `ccw` `stop`. |
| `/jog/cam?dir=D` | `CAM D`, D in `up` `down` `left` `right` `center` `stop`. |
| `/overlay/toggle` | Flips the 8x8 ToF overlay; returns `{"on"}`. No FIFO. |
| `/laser/toggle` | `OUTPUT laser on` or `off`, the opposite of the current state; returns `{"ok", "present", "on"}`. |
| `/restart` | `systemctl --user --no-block restart robot.service`. |

- Map names must match `^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$`, or the reply is `{"ok": false, "reason": "bad_name"}`.
- **Jog is a lease.** Motion continues only while the same request is repeated every `keepalive_ms`
  (150 ms, `JOG_KEEPALIVE_MS`); when they stop, the robot-side deadman stops the motors. An unknown
  `dir` gets 400. Outside idle or manual map, the reply is
  `{"ok": false, "reason": "not_idle", "state_name": ...}`, except `stop`, which is always forwarded.
  After the wake word the robot is not idle, so the pads stay disabled until that window times out.

## Page-only state

The **Status** button (video status overlay on/off) is stored in the browser's `localStorage`
(`statusOverlay`), not on the robot, so each browser keeps its own setting.

## Dance

`GET /dance/start` queues `WAKEUP`, then `DANCE` through the command FIFO. The
control page provides a **Dance** button. `{"ok": true}` confirms queuing; the
robot still checks `DANCE_ENABLE` and motion readiness. Dance uses fixed 120 BPM timing,
a 60 BPM head bob, random 20–40° turns and occasional 360° spins. Use STOP to end early.
