"""The carrier's bridge is found whatever USB interface each port's location names."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
from serial import SerialException

SCRIPT = Path(__file__).resolve().parents[2] / 'scripts' / 'carrier_usb.py'


@pytest.fixture
def usb(monkeypatch):
    spec = importlib.util.spec_from_file_location('carrier_usb', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'HAND_BACK_TIMEOUT_S', 0.05)
    return module


def port(device, pid, location):
    return SimpleNamespace(device=device, vid=0x2341, pid=pid, location=location)


def plug_in(usb, monkeypatch, before, after, open_error=None):
    """Show the ports before until the script opens the carrier, then the ports after."""
    opened = []

    def open_link():
        if open_error:
            raise open_error
        opened.append(True)

    link = SimpleNamespace(open=open_link, close=lambda: None)
    monkeypatch.setattr(usb, 'Serial', lambda: link)
    monkeypatch.setattr(usb.list_ports, 'comports', lambda: after if opened else before)


# pyserial adds the interface to the location of a device that has several: Linux names it
# 1-2:1.0 and Windows 1-2:x.0. A device with one interface is 1-2 on both.
@pytest.mark.parametrize('native, bridge', [
    ('1-2:1.0', '1-2:1.1'), ('1-2:x.0', '1-2:x.1'), ('1-2', '1-2:1.0'), ('1-2:x.0', '1-2')])
def test_the_bridge_is_matched_by_usb_port_not_by_interface(usb, monkeypatch, native, bridge):
    carrier = port('/dev/ttyACM0', usb.WIFI_NATIVE_PID, native)
    other = port('/dev/ttyACM1', usb.WIFI_BRIDGE_PID, '1-2.1:1.1')
    own = port('/dev/ttyACM2', usb.WIFI_BRIDGE_PID, bridge)
    plug_in(usb, monkeypatch, [carrier, other], [other, own])
    assert usb.upload_port('/dev/ttyACM0') == '/dev/ttyACM2'


def test_a_bridge_on_another_usb_port_is_still_refused(usb, monkeypatch):
    carrier = port('/dev/ttyACM0', usb.WIFI_NATIVE_PID, '1-2:1.0')
    other = port('/dev/ttyACM1', usb.WIFI_BRIDGE_PID, '1-20:1.0')
    plug_in(usb, monkeypatch, [carrier], [other])
    with pytest.raises(SystemExit, match='did not hand USB back'):
        usb.upload_port('/dev/ttyACM0')


def test_a_busy_carrier_port_is_an_error_message_not_a_traceback(usb, monkeypatch):
    carrier = port('/dev/ttyACM0', usb.WIFI_NATIVE_PID, '1-2:1.0')
    plug_in(usb, monkeypatch, [carrier], [], open_error=SerialException('port is busy'))
    with pytest.raises(SystemExit, match='error: .*/dev/ttyACM0.*port is busy'):
        usb.upload_port('/dev/ttyACM0')
