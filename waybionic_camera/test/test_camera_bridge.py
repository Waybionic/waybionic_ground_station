"""The camera bridge paces a video file and stops when it holds no frames, without OpenCV."""

import sys
from types import SimpleNamespace

import pytest

from waybionic_camera import camera_bridge


class Capture:
    """A video of a few frames; reading past its end fails until it is rewound."""

    def __init__(self, frames):
        self.frames, self.position, self.rewinds = frames, 0, 0

    def isOpened(self):  # noqa: N802
        return True

    def set(self, setting, value):  # noqa: A003
        if setting == 'position':
            self.rewinds += 1
            assert self.rewinds < 20, 'the bridge keeps rewinding a video without frames'
            self.position = value

    def read(self):
        if self.position >= self.frames:
            return False, None
        self.position += 1
        return True, SimpleNamespace(shape=(2, 2, 3))

    def release(self):
        pass


class Clock:
    """Time that only passes while the bridge sleeps."""

    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def time_ns(self):
        return int(self.now * 1e9)

    def get_clock_info(self, name):
        return SimpleNamespace(resolution=1e-6)

    def sleep(self, seconds):
        self.now += seconds


@pytest.fixture
def play(monkeypatch, tmp_path):
    """Run the bridge on a video file, with a station that listens after some seconds."""
    def run(frames, listens_at=0.0, sends=5):
        clock, capture, sent = Clock(), Capture(frames), []

        def sendall(data):
            sent.append(clock.now)
            if len(sent) == sends:
                raise KeyboardInterrupt

        def connect(address, timeout):
            if clock.now < listens_at:
                raise ConnectionRefusedError
            return SimpleNamespace(setsockopt=lambda *args: None, sendall=sendall,
                                   close=lambda: None)
        settings = {name: name for name in (
            'CAP_ANY', 'CAP_DSHOW', 'CAP_MSMF', 'CAP_V4L2', 'CAP_AVFOUNDATION',
            'CAP_PROP_FOURCC', 'CAP_PROP_FRAME_WIDTH', 'CAP_PROP_FRAME_HEIGHT', 'CAP_PROP_FPS',
            'IMWRITE_JPEG_QUALITY')}
        monkeypatch.setitem(sys.modules, 'cv2', SimpleNamespace(
            **settings, CAP_PROP_POS_FRAMES='position',
            VideoCapture=lambda source, backend: capture,
            VideoWriter_fourcc=lambda *letters: 0,
            imencode=lambda kind, image, options: (
                True, SimpleNamespace(tobytes=lambda: b'jpeg'))))
        monkeypatch.setattr(camera_bridge, 'time', clock)
        monkeypatch.setattr(camera_bridge, 'socket', SimpleNamespace(
            IPPROTO_TCP=0, TCP_NODELAY=0, create_connection=connect))
        video = tmp_path / 'video.mp4'
        video.touch()
        monkeypatch.setattr(sys, 'argv', [
            'camera_bridge', '--camera', str(video), '--fps', '10'])
        camera_bridge.main()
        return sent
    return run


def test_a_video_file_loops_at_the_requested_rate(play):
    assert play(frames=2) == pytest.approx([0.0, 0.1, 0.2, 0.3, 0.4])


def test_waiting_for_the_station_does_not_fast_forward_the_video(play):
    assert play(frames=2, listens_at=3.0) == pytest.approx([3.0, 3.1, 3.2, 3.3, 3.4])


def test_a_video_file_without_frames_stops_the_bridge(play):
    with pytest.raises(SystemExit, match='stopped sending frames'):
        play(frames=0)
