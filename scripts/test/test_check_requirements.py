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
"""Tests of the requirement trace check. Covers: OPS-09."""

import importlib.util
import pathlib

SCRIPT = pathlib.Path(__file__).resolve().parent.parent / 'check_requirements.py'
spec = importlib.util.spec_from_file_location('check_requirements', SCRIPT)
trace = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trace)
TAG = '// Cov' + 'ers:'  # split so this file's fixtures are not read as coverage


def workspace(tmp_path, requirements, test_text=''):
    package = tmp_path / 'astrobot-lab' / 'src' / 'astrobot_demo'
    (package / 'test').mkdir(parents=True)
    (package / 'requirements.yml').write_text(requirements)
    (package / 'test' / 'test_demo.cpp').write_text(test_text)
    return tmp_path


def entry(rid, status):
    return f'  - id: {rid}\n    status: {status}\n    text: "x"\n'


def test_active_requirement_without_test_fails(tmp_path):
    root = workspace(tmp_path, 'requirements:\n' + entry('DEM-01', 'active'))
    errors, _ = trace.check(root)
    assert any('DEM-01 has no test' in e for e in errors)


def test_active_requirement_with_test_passes(tmp_path):
    root = workspace(tmp_path, 'requirements:\n' + entry('DEM-01', 'active'),
                     TAG + ' DEM-01\n')
    errors, summary = trace.check(root)
    assert errors == [] and summary['active'] == 1


def test_several_ids_on_one_line(tmp_path):
    reqs = 'requirements:\n' + entry('DEM-01', 'active') + entry('DEM-02', 'active')
    root = workspace(tmp_path, reqs, TAG + ' DEM-01, DEM-02\n')
    assert trace.check(root)[0] == []


def test_planned_passes_until_release(tmp_path):
    root = workspace(tmp_path, 'requirements:\n' + entry('DEM-01', 'planned'))
    assert trace.check(root)[0] == []
    assert any('still planned' in e for e in trace.check(root, release=True)[0])


def test_unknown_and_closed_ids_in_tests_fail(tmp_path):
    root = workspace(tmp_path, 'requirements:\n' + entry('DEM-01', 'closed'),
                     TAG + ' DEM-01, DEM-99\n')
    errors, _ = trace.check(root)
    assert any('closed requirement DEM-01' in e for e in errors)
    assert any('unknown requirement DEM-99' in e for e in errors)


def test_duplicate_id_and_bad_status_fail(tmp_path):
    reqs = 'requirements:\n' + entry('DEM-01', 'planned') + entry('DEM-01', 'done')
    errors, _ = trace.check(workspace(tmp_path, reqs))
    assert any('already defined' in e for e in errors)
    assert any("status 'done'" in e for e in errors)


def test_repository_requirements_are_consistent():
    errors, summary = trace.check(trace.ROOT)
    assert errors == [], errors
    assert summary['total'] > 0
