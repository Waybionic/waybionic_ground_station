"""The bench tool refuses CAN IDs that address no single drive before it opens the bus."""

import pytest

from waybionic_teleop import mks_setup


@pytest.fixture(autouse=True)
def no_bus(monkeypatch):
    def open_bus(*args):
        raise AssertionError('the bus was opened')
    monkeypatch.setattr(mks_setup, 'open_bus', open_bus)


@pytest.mark.parametrize('command', [
    # Every drive obeys ID 0, so one command would change them all.
    ['set-bitrate', '0', '500000'], ['set-id', '0', '5'], ['set-id', '1', '0'],
    ['scan', '--ids', '1', '0'],
    ['set-bitrate', '2048', '500000'], ['set-id', '2048', '5'], ['set-id', '1', '2048'],
    ['scan', '--ids', '2048'], ['scan', '--ids', '-1'], ['read-error', '2048']])
def test_ids_that_are_not_one_drive_are_refused(capsys, command):
    with pytest.raises(SystemExit) as stopped:
        mks_setup.main(['--interface', 'virtual', '--channel', 'fake', *command])
    assert stopped.value.code == 2
    assert 'not a drive CAN ID from 1 to 2047' in capsys.readouterr().err


def test_the_carrier_status_id_is_refused_on_the_carrier_only(capsys):
    command = ['--channel', '/dev/fake', 'set-bitrate', '2032', '500000']
    with pytest.raises(SystemExit) as stopped:
        mks_setup.main(command)
    assert stopped.value.code == 2
    assert 'reserved for the carrier' in capsys.readouterr().err
    with pytest.raises(AssertionError, match='the bus was opened'):
        mks_setup.main(['--interface', 'virtual', *command])
