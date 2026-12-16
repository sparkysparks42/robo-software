# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Synthetic enrollment only: never read repository or operator face data."""
import logging
import pickle
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from vision.enrollment import load_enrollment


class EnrollmentTests(unittest.TestCase):
    def test_missing_corrupt_empty_and_invalid_are_optional(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'enrollment.pickle'
            logger = logging.getLogger(__name__)
            self.assertEqual(load_enrollment(path, 'encodings', 128, logger)['names'], [])
            path.write_bytes(b'not a pickle')
            self.assertEqual(load_enrollment(path, 'encodings', 128, logger)['names'], [])
            for payload in [None, {}, {'names': [], 'encodings': []},
                            {'names': ['Example'], 'encodings': [[1]]},
                            {'names': ['Example'], 'encodings': np.zeros((1, 128))},
                            {'names': ['Example'], 'encodings': np.full((1, 128), np.nan)}]:
                path.write_bytes(pickle.dumps(payload))
                self.assertEqual(load_enrollment(path, 'encodings', 128, logger)['names'], [])

    def test_valid_cpu_and_coral_vectors(self):
        with tempfile.TemporaryDirectory() as directory:
            for key, dimensions in [('encodings', 128), ('embeddings', 512)]:
                path = Path(directory) / key
                path.write_bytes(pickle.dumps({'names': ['Example'], key: np.ones((1, dimensions))}))
                loaded = load_enrollment(path, key, dimensions, logging.getLogger(__name__))
                self.assertEqual(loaded['names'], ['Example'])
                self.assertEqual(loaded[key].shape, (1, dimensions))

    def test_cpu_and_coral_detection_without_enrollment(self):
        # Mock the loader before import so this test cannot consume local enrollment.
        with patch('vision.enrollment.load_enrollment', return_value={'names': [], 'encodings': []}):
            from vision import facedetect
        box = (10, 30, 30, 10)
        recognizer = Mock()
        image = np.zeros((40, 40, 3), dtype=np.uint8)
        for backend in [facedetect.BACKEND_HOG, facedetect.edgetpu.BACKEND_CORAL]:
            with patch.dict('sys.modules', {'face_recognition': recognizer}), \
                 patch.object(facedetect, 'data', {'names': [], 'encodings': []}), \
                 patch.object(facedetect, '_face_backend', backend), \
                 patch.object(facedetect, '_recognizer', None), \
                 patch.object(facedetect, '_find_faces', return_value=[box]):
                self.assertEqual(facedetect.detectFaces(image), ([box], ['Unknown']))
        recognizer.face_encodings.assert_not_called()
