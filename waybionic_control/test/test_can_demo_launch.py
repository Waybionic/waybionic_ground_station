# Copyright 2026 Waybionic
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

"""The CAN demo gives its nodes booleans, however the launch arguments are written."""

import importlib.util
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest

LAUNCH_FILE = (Path(__file__).resolve().parents[2]
               / 'waybionic_bringup' / 'launch' / 'can_demo.launch.py')
SPEC = importlib.util.spec_from_file_location('can_demo_launch', LAUNCH_FILE)
can_demo = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(can_demo)


@pytest.mark.parametrize('text, expected', [
    ('true', True), ('True', True), ('1', True), ('false', False), ('False', False),
    ('0', False)])
def test_every_accepted_boolean_reaches_the_nodes_as_a_boolean(text, expected):
    context = LaunchContext()
    context.launch_configurations.update({
        'can_interface': 'vcan0', 'transport': 'socketcan', 'simulate_faults': text,
        'start_mock_drives': text})
    created = {}

    def record(**options):
        created[options['name']] = options
        return Node(**options)

    with patch.object(can_demo, 'Node', side_effect=record):
        can_demo.generate_launch_description()

    for node, name in (('can_host', 'mock_test_mode'), ('mock_drives', 'simulate_faults')):
        parameters = {}
        for values in evaluate_parameters(
                context, normalize_parameters(created[node]['parameters'])):
            parameters.update(values)
        assert parameters[name] is expected
        assert parameters['can_interface'] == 'vcan0'
    assert created['mock_drives']['condition'].evaluate(context) is expected
