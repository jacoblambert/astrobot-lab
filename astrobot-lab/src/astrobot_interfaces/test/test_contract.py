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
Field contract of the Astrobot interfaces. Covers: IFC-01, IFC-02.

``contract.json`` freezes the fields, types and constants of every message, service and action. A
change to an interface fails here until the contract is updated on purpose, in the same change
as its consumers. Regenerate with ``python3 test/test_contract.py --write``.
"""

import importlib
import json
import pathlib
import sys

from rclpy.serialization import serialize_message

CONTRACT = pathlib.Path(__file__).with_name('contract.json')
MESSAGES = ['GroundGrid', 'GroundMapStatus', 'KeyframeCorrection', 'KeyframePose',
            'LandmarkObservation', 'LioStatus', 'LocalizationStatus', 'RegisteredSweep',
            'SlamFramePose', 'SlamObservation', 'SlamRevision']
SERVICES = ['ComputePath', 'GetSlamSnapshot', 'ResetMap']
ACTIONS = ['FollowPath', 'NavigateTo']


def describe(cls):
    """Return the fields and the constants of one generated message class."""
    constants = {name: getattr(cls, name) for name in sorted(vars(type(cls)))
                 if name.isupper() and not name.startswith('_')}
    return {'fields': cls.get_fields_and_field_types(), 'constants': constants}


def current():
    """Return the contract of the interfaces as built."""
    out = {}
    msg = importlib.import_module('astrobot_interfaces.msg')
    srv = importlib.import_module('astrobot_interfaces.srv')
    for name in MESSAGES:
        out[f'msg/{name}'] = describe(getattr(msg, name))
    for name in SERVICES:
        service = getattr(srv, name)
        out[f'srv/{name}.Request'] = describe(service.Request)
        out[f'srv/{name}.Response'] = describe(service.Response)
    action = importlib.import_module('astrobot_interfaces.action')
    for name in ACTIONS:
        for part in ('Goal', 'Result', 'Feedback'):
            out[f'action/{name}.{part}'] = describe(getattr(getattr(action, name), part))
    return out


def test_interfaces_match_the_frozen_contract():
    frozen = json.loads(CONTRACT.read_text())
    built = current()
    assert sorted(built) == sorted(frozen)
    for name in sorted(built):
        assert built[name] == frozen[name], name


def test_every_interface_file_is_under_contract():
    package = CONTRACT.parent.parent
    files = sorted(p.stem for p in (package / 'msg').glob('*.msg'))
    assert files == sorted(MESSAGES)
    assert sorted(p.stem for p in (package / 'srv').glob('*.srv')) == sorted(SERVICES)


def test_largest_keyframe_correction_is_bounded():
    from astrobot_interfaces.msg import KeyframeCorrection, KeyframePose
    message = KeyframeCorrection()
    message.keyframes = [KeyframePose() for _ in range(KeyframeCorrection.MAX_KEYFRAMES)]
    assert len(serialize_message(message)) <= 32 * 1024


def test_largest_registered_sweep_is_bounded():
    from astrobot_interfaces.msg import RegisteredSweep
    message = RegisteredSweep()
    message.points = [0.0] * (3 * RegisteredSweep.MAX_POINTS)
    assert len(serialize_message(message)) <= 2 * 1024 * 1024


if __name__ == '__main__' and '--write' in sys.argv:
    CONTRACT.write_text(json.dumps(current(), indent=2, sort_keys=True) + '\n')
