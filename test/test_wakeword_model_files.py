# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from voice_command_catalog import build_wakeword_model_paths, missing_wakeword_models


class WakewordModelFilesTests(unittest.TestCase):
    def test_empty_public_checkout_has_missing_voice_models(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict('os.environ', {}, clear=True):
            missing = missing_wakeword_models(Path(directory), ('rowbow',))
        self.assertEqual(len(missing), 1)
        self.assertTrue(missing[0].endswith('/owwmodels/rowbow.tflite'))

    def test_private_directory_supports_realtime_without_command_classifiers(self):
        with tempfile.TemporaryDirectory() as directory, \
             patch.dict('os.environ', {'ROBO_WAKEWORD_MODEL_DIR': directory}):
            (Path(directory) / 'rowbow.tflite').write_bytes(b'test fixture')
            self.assertEqual(missing_wakeword_models(Path('/unused'), ('rowbow',)), [])
            self.assertTrue(missing_wakeword_models(Path('/unused')))
            self.assertEqual(build_wakeword_model_paths(Path('/unused'), ('rowbow',)),
                             [str(Path(directory) / 'rowbow.tflite')])
