# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Local, optional face enrollment. Only load pickle files from trusted local sources."""
import os
import pickle
from pathlib import Path

import numpy as np

# The robot's private, gitignored local/ folder (beside local/config_local.py); the environment can point elsewhere.
REPO_ROOT = Path(__file__).resolve().parents[1]
ENROLLMENT_DIR = Path(os.environ.get("ROBO_FACE_ENROLLMENT_DIR", str(REPO_ROOT / "local" / "enrollment"))).expanduser()
FACE_DATA_DIR = Path(os.environ.get("ROBO_FACE_DATA_DIR", str(ENROLLMENT_DIR / "facedata"))).expanduser()


def load_enrollment(path, key, dimensions, logger):
    """Return validated names/vectors, or an empty database if unavailable or malformed."""
    empty = {"names": [], key: []}
    try:
        with open(path, "rb") as stream:
            enrolled = pickle.load(stream)
        if not isinstance(enrolled, dict):
            raise ValueError("expected an enrollment dictionary")
        names = enrolled["names"]
        vectors = np.asarray(enrolled[key], dtype=np.float32)
        if not isinstance(names, (list, tuple)) or any(not isinstance(n, str) or not n.strip() for n in names):
            raise ValueError("expected nonempty string names")
        if len(names) == 0 and vectors.size == 0:
            return empty
        if vectors.shape != (len(names), dimensions) or not np.isfinite(vectors).all():
            raise ValueError("invalid enrollment dimensions or values")
        if np.any(np.linalg.norm(vectors, axis=1) == 0):
            raise ValueError("zero enrollment vector")
        return {"names": list(names), key: vectors}
    except Exception as exc:
        # Optional local data must never prevent face detection or robot startup.
        logger.warning("Face enrollment %s unavailable (%s); recognition disabled for this database",
                       path, type(exc).__name__)
        return empty

