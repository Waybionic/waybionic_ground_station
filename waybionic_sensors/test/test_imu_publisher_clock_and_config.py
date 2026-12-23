"""The IMU publisher survives a clock that is set back, bad rates and a failing reader."""

import math
from unittest.mock import patch

import pytest
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from scripted_imu_reader import ScriptedImuReader

from waybionic_sensors import imu_publisher_node
from waybionic_sensors.imu_messages import covariance_from_stddev, UNKNOWN_COVARIANCE
from waybionic_sensors.imu_publisher_node import ImuPublisher
from waybionic_sensors.imu_reading import GRAVITY_M_S2, ImuReading

SECOND = 1_000_000_000


class Bench:
    """A publisher driven by hand, on a clock the test sets."""

    def __init__(self, monkeypatch, context, reader=None, **parameters):
        """Create the node and record what it publishes."""
        self.now = 100 * SECOND
        self.reader = reader or ScriptedImuReader()
        monkeypatch.setattr(ImuPublisher, '_now_ns', lambda node: self.now)
        self.node = ImuPublisher(
            hardware_reader=self.reader, context=context,
            parameter_overrides=[Parameter('use_mock', value=False)] + [
                Parameter(name, value=value) for name, value in parameters.items()])
        self.samples = []
        monkeypatch.setattr(self.node._imu_publisher, 'publish', self.samples.append)
        monkeypatch.setattr(self.node._diagnostics_publisher, 'publish', lambda message: None)

    def sample(self, now_s, stamp_s=None):
        """Poll once at now_s and return whether the sample was published."""
        self.now = int(now_s * SECOND)
        stamp = self.now if stamp_s is None else int(stamp_s * SECOND)
        self.reader.enqueue(ImuReading(
            stamp_ns=stamp, angular_velocity=(0.0, 0.0, 0.0),
            linear_acceleration=(0.0, 0.0, GRAVITY_M_S2), orientation=None))
        count = len(self.samples)
        self.node._on_sample_timer()
        return len(self.samples) > count

    def report(self, now_s):
        """Run the diagnostics timer at now_s and return the reported rate, if any."""
        self.now = int(now_s * SECOND)
        with patch.object(self.node._diagnostics_builder, 'build') as build:
            self.node._on_diagnostics_timer()
        return build.call_args.args[2] if build.called else None


@pytest.fixture
def context(monkeypatch):
    """Keep these nodes out of other tests' discovery."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    context = rclpy.Context()
    rclpy.init(context=context)
    yield context
    rclpy.try_shutdown(context=context)


def test_samples_continue_after_the_clock_goes_back(monkeypatch, context):
    bench = Bench(monkeypatch, context)
    assert bench.sample(100.0)
    assert bench.sample(40.0)
    assert bench.sample(40.02)
    # Order still matters on the new time.
    assert not bench.sample(40.04, stamp_s=40.01)
    bench.node.destroy_node()


def test_an_old_sample_is_refused_while_the_clock_runs_on(monkeypatch, context):
    bench = Bench(monkeypatch, context)
    assert bench.sample(100.0)
    assert not bench.sample(100.02, stamp_s=99.0)
    bench.node.destroy_node()


def test_no_rate_is_reported_across_a_clock_that_went_back(monkeypatch, context):
    bench = Bench(monkeypatch, context)
    assert bench.sample(100.0)
    assert bench.report(101.0) == pytest.approx(1.0)
    assert bench.sample(40.0)
    assert bench.report(40.0) is None
    assert bench.sample(40.5)
    assert bench.report(41.0) == pytest.approx(1.0)
    bench.node.destroy_node()


@pytest.mark.parametrize('rate', [math.nan, math.inf])
def test_rates_that_are_not_finite_fall_back(monkeypatch, context, rate):
    bench = Bench(monkeypatch, context, publish_rate_hz=rate, diagnostics_rate_hz=rate)
    assert bench.node._sample_timer.timer_period_ns == SECOND // 50
    assert bench.node._diagnostics_timer.timer_period_ns == SECOND // 2
    bench.node.destroy_node()


@pytest.mark.parametrize('stddev', [math.nan, math.inf, -math.inf])
def test_a_stddev_that_is_not_finite_is_an_unknown_covariance(stddev):
    assert covariance_from_stddev(stddev) == list(UNKNOWN_COVARIANCE)


def test_a_reader_that_fails_to_stop_does_not_leak_the_node(monkeypatch, context):
    class FailingReader(ScriptedImuReader):

        def stop(self):
            raise OSError('unplugged')

    bench = Bench(monkeypatch, context, FailingReader())
    with patch.object(imu_publisher_node.Node, 'destroy_node') as destroy:
        with pytest.raises(OSError, match='unplugged'):
            bench.node.destroy_node()
    destroy.assert_called_once()
    imu_publisher_node.Node.destroy_node(bench.node)


def test_main_ends_quietly_when_ros_is_shut_down():
    with patch.object(imu_publisher_node, 'rclpy') as fake, \
            patch.object(imu_publisher_node, 'ImuPublisher') as publisher:
        fake.spin.side_effect = ExternalShutdownException
        imu_publisher_node.main()
    publisher.return_value.destroy_node.assert_called_once()
