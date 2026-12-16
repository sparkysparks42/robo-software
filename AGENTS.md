# Repository working guide

This code controls tracked robot hardware. Read `README.md`, `Documentation/TODO.md`, and
`hardware/HARDWARE.md` before changing hardware behavior. Configuration values in `config.py`
are authoritative; example profiles require calibration on each installation.

`Documentation/REQUIREMENTS.md` holds the numbered requirements of the robot's hardware and software system
(safety, architecture, robustness, configuration, privacy and licensing, performance, localization). Every change
must meet them; cite their IDs in reviews. Working rules belong in this file, not there.

## Safety

- Prefer injected commands and headless checks. Do not move hardware for a casual code check.
- Confirm the robot is idle and the test area is safe before live motion. Corner escape may be
  armed; reverse has no sensor protection. The committed tip state is report-only.
- Tilt safety stop (`TILT_STOP_*` in `config.py`, default ON): scope is EVERY driving behavior.
  When enabled, the controller brakes any forward command while the live `tilt_deg` stays at or
  above `TILT_STOP_DEG`, and fails closed on a stale IMU. Explore, scan, security, tag search,
  halloween and goto back off `TILT_STOP_BACKUP_IN` and turn away; `TILT_STOP_MAX_STOPS` in `TILT_STOP_WINDOW_SEC` ends the
  behavior with a STOP. Spins and reverse are not gated. The gate latches (`TILT_STOP_CLEAR_*`),
  and while it is tripped every stop brakes while awake. Power saving may release the stationary
  bridges after its idle timeout; it never clears the tilt or forward-motion gates. It reads
  robosense's `fast_tilt_deg`.
- Floor sensing fails closed after a short grace period. Preserve stale-data and motion gates.
- Never run competing camera, audio, I2C, or Coral processes alongside the robot service.
- Hardware can fail independently. Keep initialization guards, bounded recovery, and useful logs.
- A clean log is insufficient evidence: verify that the successful path logs something.

## Development and validation

- Work on a branch in the development checkout. Follow the user's deployment and publishing scope.
- A new feature may be off by default while it is developed and trialled on a robot. Once the operator has
  verified that it works, it is merged ON by default: flip its `config.py` default (and any env-var fallback) in
  the merge, and say so. Never merge an operator-verified feature switched off. A feature merged before it is
  verified stays off, and the merge message says so.
- Ask the operator for the deployment host and checkout location when they have not supplied them.
- Preserve local configuration and enrollment before deployment. See `Documentation/FACE_ENROLLMENT.md`.
- Use systemd user services (`systemctl --user`, `journalctl --user`). Verify deployed imports in a
  fresh process, restart after deployment, and observe logs for at least 20 seconds.
- Lint, type checks, and unit tests run in GitHub Actions. Never run unittest or CI tests on a robot
  or override its test guard. Validate static changes, command smoke checks, and safe live behavior
  before tests.
- Patch the name imported by the module under test, not its upstream source. Defer hardware imports.
- Keep private data, enrollment, credentials, local settings, and runtime artifacts out of Git.
  
## Architecture

- The native robosense daemon owns sensor acquisition, the servo bus and camera capture. One owner per device.
- Read `Documentation/LOCALIZATION_PLAN.md` before mapping, localization, or camera perception work; the archived
  `NAV_MAP_UPGRADE_PLAN.md` and `SLAM_PLAN.md` hold the history and sensor geometry.
- Use shared head-geometry helpers; servo commands are not physical angles.
- STOP must cancel motion directly and inhibit it until the behavior exits.
- `config.py` holds defaults; local overrides hold installation-specific calibration.
- `robotmain.py` manages startup and loop timing; `navigation/` controls movement;
  `behaviors/` holds policies; `drivers/` owns hardware; `vision/` processes camera data;
  `web/` serves the control page and HTTP API.
- Keep changes reversible, document changed behavior in the relevant guide, and state validation limits.

- Hazard recovery (`navigation/runtime.py::hazard_backup_and_turn`) is shared by every behavior.
  Roaming behaviors use scan's patrol (`behaviors/scan.py`) and its route driver; gyro recalibration
  goes through `navigation/runtime.py::hold_for_gyro_recal` everywhere. Preserve its configured backup distance and turn away from the
  floor sensor that fired; reverse has no sensor protection.
