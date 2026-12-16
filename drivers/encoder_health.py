# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

def detect_straight_drive_fault(
    sample: dict,
    moving_min_in: float = 2.0,
    stuck_max_in: float = 0.5,
    arm_sec: float = 1.0,
    elapsed_sec: float = 0.0,
):
    left_in = abs(float(sample.get('left_inches', 0.0)))
    right_in = abs(float(sample.get('right_inches', 0.0)))
    moving_min_in = max(0.0, float(moving_min_in))
    stuck_max_in = max(0.0, float(stuck_max_in))
    arm_sec = max(0.0, float(arm_sec))
    elapsed_sec = max(0.0, float(elapsed_sec))

    if elapsed_sec < arm_sec:
        return None

    if left_in >= moving_min_in and right_in <= stuck_max_in:
        return {
            'failed_side': 'right',
            'moving_side': 'left',
            'left_inches': left_in,
            'right_inches': right_in,
        }
    if right_in >= moving_min_in and left_in <= stuck_max_in:
        return {
            'failed_side': 'left',
            'moving_side': 'right',
            'left_inches': left_in,
            'right_inches': right_in,
        }
    return None
