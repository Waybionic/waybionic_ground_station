"""A held stop button keeps the arm disabled, whatever else is pressed."""

import pytest

from waybionic_teleop.gamepad import AXES, BUTTONS
from waybionic_teleop.teleop import ArmTeleop, config_from_parameters

LIMITS = {f'joint_{number}': (-1.5, 1.5) for number in range(1, 6)}
HOME = dict.fromkeys([*LIMITS, 'tool_grip'], 0.0)
DT = 0.02


@pytest.fixture
def teleop(parameters):
    return ArmTeleop(config_from_parameters(parameters('xbox_teleop.yaml', 'xbox_teleop')), LIMITS)


def update(teleop, *pressed, **axes):
    return teleop.update([axes.get(name, 0.0) for name in AXES],
                         [int(name in pressed) for name in BUTTONS], HOME, DT)


@pytest.mark.parametrize('enabled_before', [False, True])
def test_start_does_not_enable_while_stop_is_held(teleop, enabled_before):
    if enabled_before:
        update(teleop, 'start')
        update(teleop)
        assert teleop.enabled
    update(teleop, 'b')
    update(teleop, 'b', 'start')
    assert not teleop.enabled and teleop.warning and 'Release the stop button' in teleop.note
    for _ in range(20):
        assert not update(teleop, 'b', left_x=1.0)
    assert not any(teleop.targets.values())


def test_start_enables_again_once_stop_is_released(teleop):
    update(teleop, 'b')
    update(teleop, 'b', 'start')
    # Start is still down from before, so letting go of stop must not enable the arm either.
    update(teleop, 'start')
    assert not teleop.enabled
    update(teleop)
    update(teleop, 'start')
    assert teleop.enabled and not teleop.warning
