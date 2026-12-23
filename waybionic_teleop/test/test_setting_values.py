"""Settings that would remove a limit or be ignored are refused with a message."""

import math

import pytest

from waybionic_teleop.arm_profile import ArmProfile, profile_from_dict
from waybionic_teleop.teleop import config_from_parameters


@pytest.mark.parametrize('limits', [[0.0, math.inf], [-math.inf, 1.0]])
def test_the_tool_needs_finite_limits(parameters, limits):
    params = parameters('xbox_teleop.yaml', 'xbox_teleop')
    with pytest.raises(ValueError, match='tool_limits must be finite'):
        config_from_parameters({**params, 'tool_limits': limits})


@pytest.mark.parametrize('locked', [False, 0, '', []])
def test_locked_joints_that_are_not_a_mapping_are_not_ignored(locked):
    with pytest.raises(ValueError, match='map joint names'):
        profile_from_dict({'locked_joints': locked})


def test_locked_joints_may_be_left_empty():
    assert profile_from_dict({'locked_joints': None}) == ArmProfile()


def test_unknown_profile_keys_of_different_types_are_named():
    with pytest.raises(ValueError, match="unknown keys .*'2'.*'fitted'"):
        profile_from_dict({2: 0.0, 'fitted': ['elbow']})
