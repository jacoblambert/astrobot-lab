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
"""Tests of the fail-closed unit-test count. Covers: OPS-01."""

import importlib.util
import pathlib

SCRIPT = pathlib.Path(__file__).resolve().parent.parent / 'check_tests.py'
spec = importlib.util.spec_from_file_location('check_tests', SCRIPT)
counts = importlib.util.module_from_spec(spec)
spec.loader.exec_module(counts)

XUNIT = '<testsuites><testsuite>{}</testsuite></testsuites>'
PASS = '<testcase name="a"/>'
FAIL = '<testcase name="b"><failure/></testcase>'
SKIP = '<testcase name="c"><skipped/></testcase>'


def results(tmp_path, package, body):
    folder = tmp_path / package / 'test_results' / package
    folder.mkdir(parents=True)
    (folder / 'x.gtest.xml').write_text(XUNIT.format(body))
    return tmp_path


def test_no_results_fails(tmp_path):
    (tmp_path / 'pkg').mkdir()
    lines, ok = counts.check(tmp_path, {'pkg': 1})
    assert not ok and 'no test results' in lines[0]


def test_missing_package_directory_fails(tmp_path):
    assert not counts.check(tmp_path, {'pkg': 3})[1]


def test_too_few_tests_fails(tmp_path):
    build = results(tmp_path, 'pkg', PASS)
    assert not counts.check(build, {'pkg': 2})[1]
    assert counts.check(build, {'pkg': 1})[1]


def test_failure_fails_even_when_count_is_met(tmp_path):
    build = results(tmp_path, 'pkg', PASS + PASS + FAIL)
    lines, ok = counts.check(build, {'pkg': 2})
    assert not ok and '1 of 3 failed' in lines[0]


def test_skipped_tests_do_not_count(tmp_path):
    build = results(tmp_path, 'pkg', PASS + SKIP + SKIP)
    assert not counts.check(build, {'pkg': 2})[1]


def test_unreadable_result_fails(tmp_path):
    build = results(tmp_path, 'pkg', PASS)
    (build / 'pkg' / 'test_results' / 'pkg' / 'bad.xml').write_text('<testsuites>')
    assert not counts.check(build, {'pkg': 1})[1]


def test_zero_minimum_is_reported_not_passed(tmp_path):
    lines, ok = counts.check(tmp_path, {'pkg': 0})
    assert ok and lines[0].startswith('  none')


def test_ctest_records_count_when_there_is_no_xunit(tmp_path):
    folder = tmp_path / 'pkg' / 'Testing' / '20260101-0000'
    folder.mkdir(parents=True)
    (folder / 'Test.xml').write_text(
        '<Site><Testing><Test Status="passed"/><Test Status="failed"/></Testing></Site>')
    lines, ok = counts.check(tmp_path, {'pkg': 1})
    assert not ok and '1 of 2 failed' in lines[0]


def test_main_exit_status(tmp_path):
    build = results(tmp_path, 'pkg', PASS)
    assert counts.main([str(build), 'pkg:1']) == 0
    assert counts.main([str(build), 'pkg:1', 'other:1']) == 1
