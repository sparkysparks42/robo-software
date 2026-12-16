#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

"""Export a reviewed Git commit into an empty directory, excluding private working data."""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('destination', type=Path)
parser.add_argument('--ref', default='HEAD', help='Reviewed commit to export (default HEAD)')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
destination = args.destination.expanduser().resolve()
if destination == root or root in destination.parents:
    parser.error('destination must be outside the checkout')
if destination.exists() and (not destination.is_dir() or any(destination.iterdir())):
    parser.error('destination must be an empty directory')
commit = subprocess.check_output(
    ['git', 'rev-parse', '--verify', f'{args.ref}^{{commit}}'], cwd=root, text=True
).strip()
destination.mkdir(parents=True, exist_ok=True)
with tempfile.TemporaryFile() as archive:
    subprocess.run(['git', 'archive', '--format=tar', commit], cwd=root, stdout=archive, check=True)
    archive.seek(0)
    subprocess.run(['tar', '-x', '-C', str(destination)], stdin=archive, check=True)
subprocess.run([sys.executable, str(destination / 'tools/check_public_source.py'), str(destination)], check=True)
subprocess.run([sys.executable, str(destination / 'tools/check_licenses.py'), str(destination)], check=True)
print(f'Exported reviewed commit {commit} to {destination}; no Git history was copied')
