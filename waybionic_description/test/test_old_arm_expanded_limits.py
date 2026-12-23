"""The expanded old-arm URDF must keep the joint limits of the xacro it came from."""

import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import pytest

URDF = Path(__file__).resolve().parents[1] / 'urdf'
XACRO = '{http://www.ros.org/wiki/xacro}'


def xacro_limits():
    """Joint limits in radians, from the xacro's servo ranges and default calibration."""
    robot = ET.parse(URDF / 'waybionic_old_arm.urdf.xacro').getroot()
    defaults = {arg.get('name'): arg.get('default') for arg in robot.findall(f'{XACRO}arg')}

    def value(text):
        return float(re.sub(r'\$\(arg (\w+)\)', lambda match: defaults[match[1]], text))

    limits = {}
    for joint in robot.findall('joint'):
        servo = joint.find(f'{XACRO}display_limits')
        if servo is not None:
            zero, direction = value(servo.get('zero')), value(servo.get('direction'))
            limits[joint.get('name')] = sorted(
                math.radians((value(servo.get(end)) - zero) / direction)
                for end in ('minimum', 'maximum'))
    return limits


def test_expanded_limits_match_the_xacro():
    robot = ET.parse(URDF / 'waybionic_old_arm.expanded.urdf').getroot()
    expanded = {joint.get('name'): [float(joint.find('limit').get(end))
                                    for end in ('lower', 'upper')]
                for joint in robot.findall('joint') if joint.find('limit') is not None}
    expected = xacro_limits()
    assert len(expected) == 4
    assert expanded.keys() == expected.keys()
    for name, limits in expected.items():
        assert expanded[name] == pytest.approx(limits), name
