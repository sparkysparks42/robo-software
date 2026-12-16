# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

# Raspberry Pi 4B example with the custom motor PCB (config.py's default pin map).
# Copy to local/config_local.py and preserve measured calibration for the installation.

# Camera: OV9281 (mono, global shutter).
CAMERA_MODEL = "ov9281"  # config.CAMERA_MODEL_OV9281

# Head servo trims (drivers/servo.py): pan 90 / tilt 90 is this head's centre (servo hat positions 48 / 82), and
# the jog bounds those trims put at the driver clamp's validated end points.
SERVO_PAN_OFFSET_DEG = 42
SERVO_TILT_OFFSET_DEG = 8
CAM_PAN_MIN_DEG = 2.0
CAM_PAN_MAX_DEG = 172.0
CAM_TILT_MIN_DEG = 8.0
CAM_TILT_MAX_DEG = 188.0

# Logs every AprilTag sighting, not just marks (noisy).
LOG_ENABLE_DEBUG = True

# Piper as the local TTS engine (Documentation/SETUP.md section 2).
TTS_ENGINE = "PIPER"

# The native user service owns sensors and camera capture.
