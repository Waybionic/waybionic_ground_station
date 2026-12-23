"""Collision checks refuse numbers that would switch them off or bend the arm model."""

import math
from pathlib import Path

import pytest

from waybionic_teleop.collision import ArmCollision

URDF = (Path(__file__).resolve().parents[2] / 'waybionic_description' / 'urdf'
        / 'waybionic_arm.urdf').read_text(encoding='utf-8')
AXIS = '<axis xyz="0 1 0"/>'
# Folded down onto the table.
FOLDED = {'joint_1': 0.0, 'joint_2': math.pi / 2, 'joint_3': math.pi / 2, 'joint_4': 0.0,
          'joint_5': 0.0, 'tool_grip': 0.0}


@pytest.mark.parametrize('name', ['table_z', 'clearance'])
@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_a_table_height_or_clearance_that_is_not_a_number_is_refused(name, value):
    with pytest.raises(ValueError, match='must be finite'):
        ArmCollision.from_urdf(URDF, **{name: value})


def test_a_joint_axis_of_any_length_turns_the_link_the_same_way():
    assert AXIS in URDF
    stretched = ArmCollision.from_urdf(URDF.replace(AXIS, '<axis xyz="0 2 0"/>'))
    expected = ArmCollision.from_urdf(URDF)
    assert expected.hits(FOLDED)
    assert stretched.hits(FOLDED) == expected.hits(FOLDED)
    for link, (rotation, position) in expected.poses(FOLDED).items():
        turned, moved = stretched.poses(FOLDED)[link]
        assert moved == pytest.approx(position)
        for row, reference in zip(turned, rotation):
            assert row == pytest.approx(reference)


@pytest.mark.parametrize('axis, message', [
    ('0 0 0', 'zero-length axis'), ('0 nan 0', 'three finite numbers'),
    ('0 1', 'three finite numbers')])
def test_an_unusable_joint_axis_is_refused(axis, message):
    with pytest.raises(ValueError, match=message):
        ArmCollision.from_urdf(URDF.replace(AXIS, f'<axis xyz="{axis}"/>'))


@pytest.mark.parametrize('ends', ['<parent link="tool_link"/>', '<child link="tool_link"/>'])
def test_a_joint_without_both_links_is_refused(ends):
    # The teleop node reports a ValueError and stays disabled; anything else ends it.
    joint = f'<joint name="loose" type="fixed">{ends}</joint></robot>'
    with pytest.raises(ValueError, match='loose needs a parent and a child'):
        ArmCollision.from_urdf(URDF.replace('</robot>', joint))
