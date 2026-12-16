# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Synthesize sounds/halloween_ghost.wav: a loop of ghostly "whoooo" calls at different pitches.

Pure tone only (no noise/wind): each call is a soft "oo" vowel (a fundamental plus a few weak
harmonics) that swells in, bends up and then sags down in pitch, with a slow vibrato. Every call
fades fully to silence, so the file loops seamlessly under `robo halloween`.

Run: python tools/make_halloween_sound.py [out.wav]
"""

from __future__ import annotations

import sys
import wave

import numpy as np

RATE = 22050
# -20 dBFS while sounding (about where speech sits) plus 20% (+1.6 dB): operator found -20 a tad low.
TARGET_RMS = 1.2 * 10 ** (-20.0 / 20)

# (base pitch Hz, length s, pitch bend up then down as a fraction of base, gap after s)
CALLS = (
    (196.0, 2.6, 0.18, 0.9),
    (147.0, 3.2, 0.22, 1.1),
    (247.0, 2.2, 0.15, 0.8),
    (175.0, 3.0, 0.25, 1.0),
    (131.0, 3.4, 0.20, 1.4),
    (220.0, 2.4, 0.18, 1.2),
)

# Relative strength of harmonics 1..4; an "oo" vowel is mostly fundamental.
HARMONICS = (1.0, 0.35, 0.12, 0.05)


def _call(base_hz: float, dur: float, bend: float) -> np.ndarray:
    t = np.arange(int(dur * RATE)) / RATE
    x = t / dur
    # Pitch rises ~1/3 of the way in, then sags below the start: the "whoo-OOO-ooo" shape.
    contour = 1.0 + bend * np.sin(np.pi * np.clip(x / 0.7, 0.0, 1.0)) - 0.5 * bend * x**2
    vibrato = 1.0 + 0.012 * np.sin(2 * np.pi * 5.0 * t) * np.clip(x * 3, 0.0, 1.0)
    phase = 2 * np.pi * np.cumsum(base_hz * contour * vibrato) / RATE
    tone = sum(a * np.sin((k + 1) * phase) for k, a in enumerate(HARMONICS))
    # Slow swell in, long tail out, zero at both ends.
    env = np.sin(np.pi * np.clip(x / 0.3, 0.0, 1.0) / 2) ** 2 * (1 - x) ** 1.5
    return tone * env


def build() -> np.ndarray:
    parts = []
    for base_hz, dur, bend, gap in CALLS:
        parts.append(_call(base_hz, dur, bend))
        parts.append(np.zeros(int(gap * RATE)))
    dry = np.concatenate(parts)
    # One soft echo for a hollow, haunted-hallway feel; wraps around so the loop seam stays clean.
    out = dry + 0.3 * np.roll(dry, int(0.28 * RATE))
    # Level by loudness, not peak: peak-normalized to -1.4 dBFS these steady tones averaged
    # -11 dBFS, ~9 dB more sustained power than Piper speech, and the USB speaker dropped off the
    # bus (kernel "USB disconnect") 1-5 s into every playback (2026-10-15).
    sounding = out[np.abs(out) > 0.02 * np.max(np.abs(out))]
    return out * (TARGET_RMS / np.sqrt(np.mean(sounding**2)))


def main() -> None:
    path = sys.argv[1] if len(sys.argv) > 1 else "sounds/halloween_ghost.wav"
    pcm = (build() * 32767).astype("<i2")
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(pcm.tobytes())
    print(f"wrote {path} ({len(pcm) / RATE:.1f} s)")


if __name__ == "__main__":
    main()
