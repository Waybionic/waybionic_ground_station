"""Autoplay refuses settings that would crash it or leave the demo unstoppable."""

import math

import pytest
import rclpy
from rclpy.parameter import Parameter

from waybionic_teleop.autoplay_node import Autoplay


@pytest.fixture
def context(monkeypatch):
    # Keep these nodes out of other tests' discovery.
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    context = rclpy.Context()
    rclpy.init(context=context)
    yield context
    rclpy.try_shutdown(context=context)


@pytest.mark.parametrize('name, value', [
    ('rate_hz', 0.0), ('rate_hz', -120.0), ('rate_hz', math.nan), ('rate_hz', math.inf),
    ('idle_s', -1.0), ('idle_s', math.nan), ('idle_s', math.inf),
    # The operator could never move a stick or trigger far enough to stop the demo.
    ('deadzone', 1.0), ('deadzone', math.nan), ('deadzone', -0.1)])
def test_an_unusable_setting_is_named(context, name, value):
    with pytest.raises(ValueError, match=name):
        Autoplay(context=context, parameter_overrides=[Parameter(name, value=value)])


def test_the_limits_themselves_are_usable(context):
    node = Autoplay(context=context, parameter_overrides=[
        Parameter('idle_s', value=0.0), Parameter('deadzone', value=0.0)])
    assert (node.idle, node.deadzone) == (0.0, 0.0)
    node.destroy_node()
