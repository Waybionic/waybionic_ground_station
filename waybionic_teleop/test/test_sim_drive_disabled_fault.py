"""Clearing the simulated disabled fault keeps what the host asked for while it was active."""

from waybionic_teleop import mks_can
from waybionic_teleop.sim_drives import SimulatedServo

REFUSED = mks_can.frame(1, mks_can.ABSOLUTE_AXIS, [0])
RUNNING = mks_can.frame(1, mks_can.ABSOLUTE_AXIS, [1])


def faulted_servo(enabled):
    servo = SimulatedServo(1)
    servo.receive(mks_can.set_mode(1))
    servo.receive(mks_can.enable(1, enabled))
    servo.set_test_fault('disabled')
    return servo


def move(servo):
    return servo.receive(mks_can.absolute_axis(1, 0x4000, 60, 0))


def test_a_disable_during_the_fault_outlasts_it():
    servo = faulted_servo(enabled=True)
    servo.receive(mks_can.enable(1, False))
    servo.set_test_fault()
    assert not servo.enabled
    assert move(servo) == [REFUSED]


def test_an_enable_during_the_fault_takes_effect_when_it_clears():
    servo = faulted_servo(enabled=False)
    servo.receive(mks_can.enable(1, True))
    assert not servo.enabled
    assert move(servo) == [REFUSED]
    servo.set_test_fault()
    assert move(servo) == [RUNNING]


def test_a_power_cycle_during_the_fault_comes_back_disabled():
    servo = faulted_servo(enabled=True)
    servo.power_cycle()
    servo.set_test_fault()
    assert not servo.enabled
    servo.receive(mks_can.set_mode(1))
    assert move(servo) == [REFUSED]
