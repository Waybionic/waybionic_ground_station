"""The controller bridges refuse unusable options and outlast a network that comes and goes."""

import ctypes
import sys
from types import SimpleNamespace

import pytest

from waybionic_teleop import gamepad, sdl_bridge, xinput_bridge

RECEIVER = ('127.0.0.1', 47300)


@pytest.mark.parametrize('bridge', [xinput_bridge, sdl_bridge])
@pytest.mark.parametrize('option, value', [
    ('--rate', '0'), ('--rate', '-1'), ('--rate', 'nan'), ('--rate', 'inf'),
    ('--port', '0'), ('--port', '65536')])
def test_unusable_options_are_refused_with_a_usage_message(
        monkeypatch, capsys, bridge, option, value):
    # An accepted value would otherwise start the bridge, which only Ctrl+C ends.
    monkeypatch.setitem(sys.modules, 'pygame', None)
    monkeypatch.setattr(xinput_bridge, 'load_xinput', lambda: sys.exit('the bridge started'))
    monkeypatch.setattr(sys, 'argv', ['bridge', option, value])
    with pytest.raises(SystemExit) as stopped:
        bridge.main()
    assert stopped.value.code == 2
    assert 'rate must be positive and finite' in capsys.readouterr().err


class FlakySocket:
    """Lose the network for the second and third packets."""

    def __init__(self):
        self.attempts, self.packets, self.closed = 0, [], False

    def setblocking(self, flag):
        pass

    def sendto(self, packet, receiver):
        self.attempts += 1
        if self.attempts in (2, 3):
            raise OSError(10065, 'No route to host')
        self.packets.append((gamepad.unpack(packet), receiver))

    def recvfrom(self, size):
        raise BlockingIOError

    def close(self):
        self.closed = True


def network(sock):
    return SimpleNamespace(AF_INET=0, SOCK_DGRAM=0, gethostbyname=lambda host: host,
                           socket=lambda family, kind: sock)


def clock(sock, attempts):
    """Return a time module that stops the bridge as Ctrl+C does after some packets."""
    def sleep(seconds):
        if sock.attempts >= attempts:
            raise KeyboardInterrupt
    return SimpleNamespace(monotonic=lambda: 0.01 * sock.attempts, sleep=sleep)


def check_recovery(sock, output):
    assert sock.closed and sock.attempts == 5
    assert [packet[0] for packet, _ in sock.packets] == [1, 4, 5]
    assert {receiver for _, receiver in sock.packets} == {RECEIVER}
    assert output.count('No route to host') == 1


def test_the_xbox_bridge_carries_on_after_a_network_error(monkeypatch, capsys):
    sock = FlakySocket()

    def get_state(slot, state):
        ctypes.cast(state, ctypes.POINTER(xinput_bridge.XInputState)).contents.packet_number = 1
        return xinput_bridge.ERROR_SUCCESS
    monkeypatch.setattr(xinput_bridge, 'load_xinput', lambda: (get_state, lambda *args: 0))
    monkeypatch.setattr(xinput_bridge, 'socket', network(sock))
    monkeypatch.setattr(xinput_bridge, 'time', clock(sock, 5))
    monkeypatch.setattr(sys, 'argv', ['xinput_bridge'])
    xinput_bridge.main()
    check_recovery(sock, capsys.readouterr().out)


def test_the_dualsense_bridge_carries_on_after_a_network_error(monkeypatch, capsys):
    sock = FlakySocket()
    sdl = SimpleNamespace(init=lambda: None, quit=lambda: None, get_count=lambda: 0)
    pygame = SimpleNamespace(
        HIDDEN=0, event=SimpleNamespace(pump=lambda: None), display=SimpleNamespace(
            init=lambda: None, set_mode=lambda size, flags: None, quit=lambda: None))
    monkeypatch.setitem(sys.modules, 'pygame', pygame)
    monkeypatch.setitem(sys.modules, 'pygame._sdl2', SimpleNamespace(controller=sdl))
    monkeypatch.setenv('SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS', '1')
    monkeypatch.setattr(sdl_bridge, 'socket', network(sock))
    monkeypatch.setattr(sdl_bridge, 'time', clock(sock, 5))
    monkeypatch.setattr(sys, 'argv', ['sdl_bridge'])
    sdl_bridge.main()
    check_recovery(sock, capsys.readouterr().out)
