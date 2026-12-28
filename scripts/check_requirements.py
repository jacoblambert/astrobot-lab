#!/usr/bin/env python3
# Copyright 2026 Open Space Systems
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Trace requirements to tests.

Each package may hold a ``requirements.yml``. A test covers a requirement by naming it in a
comment: ``Covers: LIO-012, LIO-013``. The check fails when

- an ``active`` requirement has no covering test;
- a test names an id that no requirements file defines, or one that is ``closed``;
- an id is defined twice, or a status is not one of planned / active / closed.

``planned`` requirements are counted and listed but do not fail, unless ``--release`` is given:
a release may not carry planned requirements.

Usage: scripts/check_requirements.py [--release] [--list]
"""

import argparse
import pathlib
import re
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
SOURCES = [
    'astrobot-lab/src/astrobot_*/requirements.yml',
    'scripts/requirements.yml',
    'research/docs/implementation/requirements-unassigned.yml',  # development branch only
]
TEST_GLOBS = ['astrobot-lab/src/astrobot_*/test/**/*', 'scripts/test/**/*']
COVERS = re.compile(r'Covers:\s*([A-Z]{2,5}-\d{2,3}(?:\s*,\s*[A-Z]{2,5}-\d{2,3})*)')
STATUSES = ('planned', 'active', 'closed')


def load_requirements(root):
    """Return ({id: entry}, [errors]); each entry gains a 'file' key."""
    found, errors = {}, []
    for pattern in SOURCES:
        for path in sorted(root.glob(pattern)):
            data = yaml.safe_load(path.read_text()) or {}
            for entry in data.get('requirements') or []:
                rid = entry.get('id')
                where = path.relative_to(root)
                if not rid or not re.fullmatch(r'[A-Z]{2,5}-\d{2,3}', str(rid)):
                    errors.append(f'{where}: invalid id {rid!r}')
                    continue
                if entry.get('status') not in STATUSES:
                    errors.append(f'{where}: {rid} has status {entry.get("status")!r}')
                if not str(entry.get('text') or '').strip():
                    errors.append(f'{where}: {rid} has no text')
                if rid in found:
                    errors.append(f'{where}: {rid} already defined in {found[rid]["file"]}')
                    continue
                found[rid] = dict(entry, file=str(where))
    return found, errors


def load_coverage(root):
    """Return {id: [test files that name it]}."""
    covered = {}
    for pattern in TEST_GLOBS:
        for path in sorted(root.glob(pattern)):
            if not path.is_file() or path.suffix not in ('.cpp', '.hpp', '.py', '.sh', '.bats'):
                continue
            for match in COVERS.finditer(path.read_text(errors='replace')):
                for rid in re.split(r'\s*,\s*', match.group(1)):
                    covered.setdefault(rid, []).append(str(path.relative_to(root)))
    return covered


def check(root, release=False):
    """Return (errors, summary dict)."""
    requirements, errors = load_requirements(root)
    covered = load_coverage(root)
    for rid, entry in sorted(requirements.items()):
        if entry.get('status') == 'active' and rid not in covered:
            errors.append(f'{entry["file"]}: active requirement {rid} has no test')
        if entry.get('status') == 'planned' and release:
            errors.append(f'{entry["file"]}: {rid} is still planned')
    for rid, files in sorted(covered.items()):
        if rid not in requirements:
            errors.append(f'{files[0]}: covers unknown requirement {rid}')
        elif requirements[rid].get('status') == 'closed':
            errors.append(f'{files[0]}: covers closed requirement {rid}')
    counts = {s: sum(1 for e in requirements.values() if e.get('status') == s) for s in STATUSES}
    return errors, dict(counts, total=len(requirements), requirements=requirements,
                        covered=covered)


def main(argv=None):
    """Run the check and print a one-line summary; return the exit status."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--release', action='store_true', help='planned requirements fail')
    parser.add_argument('--list', action='store_true', help='print every requirement')
    parser.add_argument('--root', type=pathlib.Path, default=ROOT)
    args = parser.parse_args(argv)
    errors, summary = check(args.root, args.release)
    if args.list:
        for rid, entry in sorted(summary['requirements'].items()):
            tests = len(summary['covered'].get(rid, []))
            print(f'{rid:8} {entry.get("status"):8} tests={tests} {entry["file"]}')
    for error in errors:
        print(f'  {error}')
    print(f'requirements: {summary["total"]} total, {summary["active"]} active, '
          f'{summary["planned"]} planned, {summary["closed"]} closed; {len(errors)} errors')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
