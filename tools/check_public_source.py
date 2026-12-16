#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Check an exported source directory, never print matching secret values."""
import argparse
import re
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('directory', type=Path)
args = parser.parse_args()
patterns = [
    rb'-----BEGIN (?:RSA |EC |OPENSSH )?PRIVATE KEY-----',
    rb'\bgh[pousr]_[A-Za-z0-9]{30,}\b',
    rb'\bAKIA[A-Z0-9]{16}\b',
    rb'\bsk-[A-Za-z0-9_-]{32,}\b',
    rb'(?i)https?://[^\s/]+\.ts\.net\b',
    rb'/home/[a-zA-Z][a-zA-Z0-9_-]*/',
]
forbidden = {'encodings.pickle', 'face_embeddings.pickle', 'config_local.py', '.env', '.env.local',
             'CHANGE' + 'LOG.md'}
failures = []
for path in sorted(args.directory.rglob('*')):
    relative = path.relative_to(args.directory)
    if '.git' in relative.parts or not path.is_file():
        continue
    private_dirs = {'facedata', 'alerts', 'security_images', 'recordings', 'photos', 'audits'}
    if (path.name in forbidden or relative.parts[0] == 'maps'
            or any(part in private_dirs for part in relative.parts)):
        failures.append(f'{relative}: private artifact')
    data = path.read_bytes()
    for number, pattern in enumerate(patterns, 1):
        if re.search(pattern, data):
            failures.append(f'{relative}: privacy pattern {number}')
if failures:
    raise SystemExit('\n'.join(failures))
print('Public source inventory and privacy checks passed')
