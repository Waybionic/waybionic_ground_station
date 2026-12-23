"""An orientation that is not a rotation must not reach the demo topic or TF."""

import pytest

from waybionic_sensors.imu_reading import GRAVITY_M_S2, ImuReading
from waybionic_sensors.imu_sample_validation import REASON_INVALID, rejection_reason


def reason(orientation):
    """Return why a reading with this orientation is rejected, or None."""
    return rejection_reason(ImuReading(
        stamp_ns=1, angular_velocity=(0.0, 0.0, 0.0),
        linear_acceleration=(0.0, 0.0, GRAVITY_M_S2), orientation=orientation))


@pytest.mark.parametrize('orientation', [
    (0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.5), (0.0, 0.0, 0.0, 2.0), (1e200, 0.0, 0.0, 1e200),
    (1.0, 1.0, 1.0, 1.0)])
def test_a_quaternion_of_the_wrong_length_is_invalid(orientation):
    assert reason(orientation) == REASON_INVALID


@pytest.mark.parametrize('orientation', [
    None, (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0, -1.0), (0.5, 0.5, 0.5, 0.5),
    # A driver's rounding, here to three digits, stays within what tf2 accepts.
    (0.707, 0.0, 0.0, 0.707)])
def test_a_rotation_is_accepted(orientation):
    assert reason(orientation) is None
