#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Verify model redistribution policy in an exported source tree."""
import argparse
import hashlib
import json
from pathlib import Path


def check_model_licenses(root: Path) -> list[str]:
    manifest = json.loads((root / 'LICENSES/model-manifest.json').read_text())
    failures = []
    approved = {entry['path']: entry for entry in manifest['approved_models']}
    for name, entry in approved.items():
        path = root / name
        if not path.is_file():
            failures.append(f'{name}: approved model missing')
        elif hashlib.sha256(path.read_bytes()).hexdigest() != entry['sha256']:
            failures.append(f'{name}: model changed; license review required')
        if not (root / entry['license_file']).is_file():
            failures.append(f'{name}: required license text missing')
    for directory in ['models', 'owwmodels']:
        for path in (root / directory).rglob('*.tflite'):
            name = path.relative_to(root).as_posix()
            if name not in approved:
                failures.append(f'{name}: no public redistribution approval')
    for entry in manifest['excluded_models']:
        for path in root.glob(entry['path']):
            if path.is_file():
                failures.append(f'{path.relative_to(root)}: excluded model included in public source')
    return failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    failures = check_model_licenses(args.directory)
    if failures:
        raise SystemExit('\n'.join(failures))
    print('Export model licenses and checksums verified')


if __name__ == '__main__':
    main()
