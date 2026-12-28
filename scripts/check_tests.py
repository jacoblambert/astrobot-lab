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
Count the unit tests that ran in a colcon build tree and fail closed.

For each ``package:minimum`` argument, read the xunit files under ``<build>/<package>`` (gtest,
pytest and CTest results) and fail when fewer than ``minimum`` test cases ran, when any failed
or errored, or when a package with a minimum above zero has no result file at all. A package
without tests must be listed with ``:0``, so the absence of tests is a recorded decision.

Usage: scripts/check_tests.py <build dir> <package>:<minimum> ...
"""

import pathlib
import sys
import xml.etree.ElementTree as ElementTree


def package_results(build, package):
    """Return (ran, failed, files) for one package of a colcon build tree."""
    base = pathlib.Path(build) / package
    files = sorted(base.glob('test_results/**/*.xml')) + sorted(base.glob('pytest.xml'))
    ran = failed = 0
    for path in files:
        try:
            root = ElementTree.parse(path).getroot()
        except ElementTree.ParseError:
            failed += 1  # an unreadable result is a failure, never a skip
            continue
        for case in root.iter('testcase'):
            if case.find('skipped') is not None:
                continue
            ran += 1
            if case.find('failure') is not None or case.find('error') is not None:
                failed += 1
    if not files:  # plain add_test executables: CTest's own record
        for path in sorted(base.glob('Testing/*/Test.xml')):
            files.append(path)
            for test in ElementTree.parse(path).getroot().iter('Test'):
                status = test.get('Status')
                if status is None:
                    continue
                ran += 1
                failed += status != 'passed'
    return ran, failed, files


def check(build, expected):
    """Return (lines, ok) for ``expected`` = {package: minimum}."""
    lines, ok = [], True
    for package, minimum in expected.items():
        ran, failed, files = package_results(build, package)
        if minimum == 0 and ran == 0:
            lines.append(f'  none  {package} (no tests yet)')
            continue
        problem = None
        if not files:
            problem = 'no test results'
        elif failed:
            problem = f'{failed} of {ran} failed'
        elif ran < minimum:
            problem = f'{ran} ran, at least {minimum} expected'
        if problem:
            ok = False
            lines.append(f'  FAIL  {package}: {problem}')
        else:
            lines.append(f'  ok    {package} ({ran} tests)')
    return lines, ok


def main(argv=None):
    """Check the packages named on the command line; return the exit status."""
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) < 2:
        print(__doc__)
        return 2
    expected = {}
    for item in argv[1:]:
        package, _, minimum = item.partition(':')
        expected[package] = int(minimum)
    lines, ok = check(argv[0], expected)
    print('\n'.join(lines))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
