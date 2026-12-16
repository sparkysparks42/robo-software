# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import hashlib
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

spec = importlib.util.spec_from_file_location('check_licenses',
                                            Path(__file__).resolve().parents[1] / 'tools/check_licenses.py')
assert spec is not None and spec.loader is not None
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)


class ModelLicenseExportTests(unittest.TestCase):
    def test_export_rejects_changed_or_unreviewed_weights(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'LICENSES').mkdir()
            (root / 'models').mkdir()
            model = root / 'models/detector.tflite'
            model.write_bytes(b'approved fixture')
            (root / 'LICENSES/Apache-2.0.txt').write_text('fixture')
            manifest = {'approved_models': [{'path': 'models/detector.tflite',
                        'sha256': hashlib.sha256(model.read_bytes()).hexdigest(),
                        'license_file': 'LICENSES/Apache-2.0.txt'}],
                        'excluded_models': [{'path': 'owwmodels/*.tflite'}]}
            (root / 'LICENSES/model-manifest.json').write_text(json.dumps(manifest))
            self.assertEqual(checker.check_model_licenses(root), [])
            model.write_bytes(b'changed fixture')
            self.assertTrue(any('model changed' in f for f in checker.check_model_licenses(root)))
            (root / 'owwmodels').mkdir()
            (root / 'owwmodels/uncleared.tflite').write_bytes(b'unreviewed fixture')
            self.assertTrue(any('no public redistribution approval' in f
                                for f in checker.check_model_licenses(root)))
