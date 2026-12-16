# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import os
from pathlib import Path
from typing import Iterable, Optional

VOICE_WAKEWORD_MODELS = (
    "rowbow",
    "Sleep",
    "Find_April_Tag",
    "Follow_Line",
    "stop",
    "Scan",
    "Go_To",
    "one",
    "map",
    "explore",
    "list_commands",
    "relocalize",
    "escape",
    "get_status",
    "two",
    "three",
    "four",
    "five",
    "six",
    "seven",
    "eight",
    "nine",
    "ten",
)

VOICE_COMMAND_SPEECH = (
    "rowbow",
    "sleep",
    "find april tag",
    "follow line",
    "stop",
    "scan",
    "go to",
    "one",
    "map",
    "explore",
    "list commands",
    "relocalize",
    "escape",
    "get status",
    "two",
    "three",
    "four",
    "five",
    "six",
    "seven",
    "eight",
    "nine",
    "ten",
)


# Digit wake-word models -> the tag id they supply for the goto-digit state machine (see
# audio_pipeline.py::CheckForAudioCommand). Only "one" through "ten" are trained models, so that is
# the reachable range for a spoken "goto <tag>" -- no "eleven"/"twelve"/etc. exist.
VOICE_GOTO_DIGIT_WORDS = {
    "one": 1,
    "two": 2,
    "three": 3,
    "four": 4,
    "five": 5,
    "six": 6,
    "seven": 7,
    "eight": 8,
    "nine": 9,
    "ten": 10,
}


def build_wakeword_model_paths(repo_root: Path, models: Optional[Iterable[str]] = None) -> list[str]:
    """Path(s) to the .tflite model(s) openwakeword should load.

    models defaults to every model (today's openwakeword-mode behavior, unchanged). Pass a
    restricted iterable -- e.g. ("rowbow",) -- to load only the general wake trigger, which is all
    the OpenAI-Realtime audio interface needs (see audio_openai_realtime.py): it does not use the
    other per-phrase direct-command models at all once general understanding exists downstream.
    """
    chosen = tuple(models) if models is not None else VOICE_WAKEWORD_MODELS
    directory = Path(os.environ.get("ROBO_WAKEWORD_MODEL_DIR", str(repo_root / "owwmodels"))).expanduser()
    return [str(directory / f"{model}.tflite") for model in chosen]


def missing_wakeword_models(repo_root: Path, models: Optional[Iterable[str]] = None) -> list[str]:
    """Missing required classifiers; no inference or device access."""
    return [path for path in build_wakeword_model_paths(repo_root, models) if not Path(path).is_file()]
