"""Launch arguments reach the nodes as the types they declare, however they are written."""

import importlib.util
from pathlib import Path
import shutil
from unittest.mock import patch

from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT.parent / 'waybionic_description/urdf/waybionic_arm.urdf'


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'launch' / f'{name}.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


GROUND_STATION, OLD_ARM, DISPLAY = map(load, ('ground_station', 'old_arm', 'display'))


def created_nodes(module, build):
    """Return the options of every node that build creates."""
    created = []

    def record(**options):
        created.append(options)
        return Node(**options)

    with patch.object(module, 'Node', side_effect=record):
        build()
    return created


def values(options, name, context):
    """Return what each parameter called name comes to when the node starts."""
    return [
        evaluate_parameters(context, normalize_parameters([parameters]))[0][name]
        for parameters in options.get('parameters', [])
        if isinstance(parameters, dict) and name in parameters]


@pytest.fixture
def context():
    result = LaunchContext()
    result.launch_configurations.update(GROUND_STATION.BOOLEAN_OPTIONS)
    result.launch_configurations['effective_rvizconfig'] = 'layout.rviz'
    return result


@pytest.mark.parametrize('text, expected', [
    ('true', True), ('True', True), ('1', True), ('false', False), ('False', False),
    ('0', False)])
def test_every_accepted_boolean_reaches_the_nodes_as_a_boolean(context, text, expected):
    context.launch_configurations.update({'use_sim_time': text, 'follow_camera': text})
    created = created_nodes(GROUND_STATION, GROUND_STATION.generate_launch_description)
    created += created_nodes(GROUND_STATION, lambda: GROUND_STATION._launch_rviz(context))
    for name, least in (('use_sim_time', 3), ('follow', 1)):
        found = [value for options in created for value in values(options, name, context)]
        assert len(found) >= least
        assert all(value is expected for value in found), (name, found)


@pytest.mark.parametrize('text, expected', [('3', 3.0), ('0.5', 0.5)])
def test_a_whole_number_of_seconds_is_a_segment_duration(context, text, expected):
    context.launch_configurations['motion_test_segment_duration'] = text
    created = created_nodes(OLD_ARM, OLD_ARM.generate_launch_description)
    found = [value for options in created
             for value in values(options, 'segment_duration', context)]
    assert found == [expected, expected]
    assert all(isinstance(value, float) for value in found)


@pytest.mark.parametrize('port', ['', '5', '/dev/ttyACM0'])
@pytest.mark.parametrize('dry_run, expected', [('1', True), ('true', True), ('0', False)])
def test_the_arduino_bridge_gets_the_types_it_declares(context, port, dry_run, expected):
    context.launch_configurations.update({
        'arduino_port': port, 'arduino_baud': '115200', 'arduino_dry_run': dry_run})
    created = created_nodes(OLD_ARM, OLD_ARM.generate_launch_description)
    bridge = next(options for options in created if options['executable'] == 'arduino_bridge')
    assert values(bridge, 'port', context) == [port]
    assert values(bridge, 'baud', context) == [115200]
    assert values(bridge, 'dry_run', context)[0] is expected


@pytest.mark.parametrize('module, suffix', [
    (GROUND_STATION, '.urdf'), (DISPLAY, '.xacro'), (DISPLAY, '.urdf')])
def test_a_model_path_may_contain_spaces(context, tmp_path, module, suffix):
    model = tmp_path / 'my models' / f'arm{suffix}'
    model.parent.mkdir()
    shutil.copy(URDF, model)
    context.launch_configurations['model'] = str(model)
    build = (module.generate_launch_description if module is GROUND_STATION
             else lambda: module._launch_nodes(context))
    publisher = next(options for options in created_nodes(module, build)
                     if options['package'] == 'robot_state_publisher')
    description, = values(publisher, 'robot_description', context)
    assert '<robot' in description and 'tool_link' in description


def test_a_urdf_that_is_not_yaml_is_still_a_model(context, tmp_path):
    model = tmp_path / 'arm.urdf'
    text = '<robot name="arm">\n  <!-- note: a: b -->\n  <link name="base_link"/>\n</robot>\n'
    model.write_text(text, encoding='utf-8')
    context.launch_configurations['model'] = str(model)
    publisher, = created_nodes(DISPLAY, lambda: DISPLAY._launch_nodes(context))
    assert values(publisher, 'robot_description', context) == [text]
