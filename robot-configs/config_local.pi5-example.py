# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

# robot2's config_local.py: overrides of config.py for this robot (Raspberry Pi 5, tracked chassis,
# custom motor PCB). On robot2, config_local.py at the repo root is a symlink to this file.

# Camera: OV9281 (mono, global shutter), mounted right side up.
CAMERA_MODEL = "ov9281"  # config.CAMERA_MODEL_OV9281
CAMERA_ROTATE_180 = False
# Native sensor mode for the CPU-side vision; the person/face detectors get it downsampled to 640x400
# (config.CAMERA_DETECTOR_SIZE). Must match robosense/config/pi5-example.toml [camera] width/height.
CAMERA_CAPTURE_SIZE_OVERRIDE = (1280, 800)
APRILTAG_NTHREADS = 2

# Motor PWM on GPIO18/19 like robot1, which RP1 numbers as PWM0 channels 2/3 (`pinctrl get 18,19`).
MOTOR_LEFT_PWM_CHANNEL = 3   # GPIO19, PWM0_CHAN3
MOTOR_RIGHT_PWM_CHANNEL = 2  # GPIO18, PWM0_CHAN2

# Battery monitor, low-battery shutdown and return-home.
BATTERY_SHUTDOWN_ENABLE = True
BATTERY_RETURN_HOME_ENABLE = True

# Voice: OpenAI Realtime agent; Piper is the local TTS fallback (Documentation/SETUP.md section 2).
AUDIO_INTERFACE = "OPENAI_REALTIME"
TTS_ENGINE = "PIPER"

PERSON_MAP_TOF_CROSSCHECK = True

# The right motor's leads are reversed at J7: its DIR is flipped in software.
MOTOR_RIGHT_DIR_INVERT = True

# Head servo trims (drivers/servo.py): pan 90 / tilt 90 is robot2's head centre (straight ahead,
# level), set by eye against a wall tag and the laser dot.
SERVO_PAN_OFFSET_DEG = 35.3
SERVO_TILT_OFFSET_DEG = 0
# Pan jog limits across the full travel; 165 is servo-hat position 129.7, inside the clamp of 130.
CAM_PAN_MIN_DEG = 15.0
CAM_PAN_MAX_DEG = 165.0
# The head geometry's straight-ahead pan is home (90). config.py derives CAM_STRAIGHT_PAN_DEG from
# VL53L5CX_PAN_ZERO_DEG before it reads this file, so both are set (90 + 0.1 / 1.124: the camera's
# yaw from the 8x8).
VL53L5CX_PAN_ZERO_DEG = 90.0
CAM_STRAIGHT_PAN_DEG = 90.09
