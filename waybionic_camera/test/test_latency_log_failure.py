"""A frame log that cannot be written, or a limit that is NaN, must not hide the delay report."""

import math
from pathlib import Path

import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage

from waybionic_camera.latency_monitor import LatencyMonitor

NAMESPACE = '/camera_log_test'
# Every write to this device fails with "No space left on device".
FULL_DISK = Path('/dev/full')


@pytest.fixture
def create():
    context = rclpy.Context()
    rclpy.init(context=context)
    nodes = []

    def build(**parameters):
        node = LatencyMonitor(context=context, namespace=NAMESPACE, parameter_overrides=[
            Parameter('diagnostics_topic', value=f'{NAMESPACE}/diagnostics'),
            *(Parameter(name, value=value) for name, value in parameters.items())])
        nodes.append(node)
        return node

    yield build
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown(context=context)


@pytest.fixture
def on_full_disk(create, monkeypatch):
    if not FULL_DISK.exists():
        pytest.skip('needs /dev/full')
    node = create(log_csv=str(FULL_DISK))
    reports = []
    monkeypatch.setattr(node.publisher, 'publish', reports.append)
    return node, reports


def test_reports_go_on_when_the_disk_is_full(on_full_disk):
    node, reports = on_full_disk
    for _ in range(2):
        node.on_image(CompressedImage())
        node.report()
    assert [status.values[2].value for report in reports for status in report.status] == ['1', '2']
    assert node.log is None and node.log_file.closed
    node.close()


def test_frames_are_still_counted_when_a_write_fails(on_full_disk):
    node, _ = on_full_disk
    # Enough rows to fill the file's buffer, so a write fails before the first report.
    for _ in range(1000):
        node.on_image(CompressedImage())
    assert node.stats.total == 1000 and node.log is None


def test_closing_a_log_on_a_full_disk_does_not_stop_the_shutdown(on_full_disk):
    node, _ = on_full_disk
    node.on_image(CompressedImage())
    node.close()
    assert node.log_file.closed


def test_the_log_holds_every_frame(create, tmp_path):
    path = tmp_path / 'frames.csv'
    node = create(log_csv=str(path))
    node.on_image(CompressedImage())
    node.on_image(CompressedImage())
    node.close()
    assert [line.split(',')[0] for line in path.read_text('utf-8').splitlines()] == [
        'frame', '1', '2']


@pytest.mark.parametrize('name', ['max_delay_ms', 'min_fps', 'max_gap_ms'])
def test_a_limit_that_is_not_a_number_is_refused(create, name):
    with pytest.raises(ValueError, match='must not be NaN'):
        create(**{name: math.nan})
