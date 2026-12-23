"""One bridge that cannot be accepted does not stop the receiver serving the next."""

import socket
import time

import pytest
import rclpy
from rclpy.parameter import Parameter

from waybionic_camera import camera_receiver
from waybionic_camera.frames import pack

JPEG = b'\xff\xd8frame\xff\xd9'


class FailingOnce:
    """A listening socket whose first connection is lost while it waits in the queue."""

    def __init__(self, server):
        self.server = server
        self.failed = False

    def accept(self):
        if not self.failed:
            self.failed = True
            raise ConnectionAbortedError('the bridge gave up')
        return self.server.accept()

    def __getattr__(self, name):
        return getattr(self.server, name)


@pytest.fixture
def receiver(monkeypatch):
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    create_server = socket.create_server
    monkeypatch.setattr(camera_receiver.socket, 'create_server',
                        lambda address: FailingOnce(create_server(address)))
    context = rclpy.Context()
    rclpy.init(context=context)
    node = camera_receiver.CameraReceiver(
        context=context, parameter_overrides=[Parameter('port', value=0)])
    yield node
    node.close()
    node.destroy_node()
    rclpy.try_shutdown(context=context)


def test_the_next_bridge_is_served_after_a_failed_accept(receiver, monkeypatch):
    images = []
    monkeypatch.setattr(receiver.image_publisher, 'publish', images.append)
    with socket.create_connection(('127.0.0.1', receiver.port), timeout=5.0) as bridge:
        bridge.sendall(pack(1, 1_000_000_000, 640, 480, JPEG))
        deadline = time.monotonic() + 5.0
        while not images and time.monotonic() < deadline:
            time.sleep(0.01)
    assert [bytes(image.data) for image in images] == [JPEG]


def test_closing_still_ends_the_thread(receiver):
    receiver.close()
    assert not receiver.thread.is_alive()
