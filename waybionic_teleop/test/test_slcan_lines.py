"""Only a well-formed data frame line from the carrier may become a drive's reply."""

import pytest

from waybionic_teleop.slcan_bus import parse_line


@pytest.mark.parametrize('line, frame', [
    (b't00123134', (1, b'\x31\x34')), (b't7f00', (0x7F0, b'')),
    (b't7FF8000102030405aBfF', (0x7FF, bytes([0, 1, 2, 3, 4, 5, 0xAB, 0xFF])))])
def test_data_frames_are_read(line, frame):
    assert parse_line(line) == frame


@pytest.mark.parametrize('line', [
    b't+1223134', b't 1223134', b't1_223134',  # int() takes a sign, spaces and underscores
    b'tFFF0', b't8000',  # not 11-bit IDs
    b't0012 31 4', b't001231 34', b't00123 134',  # bytes.fromhex() skips spaces
    b't0019313233343536373839', b't00123', b't0012313', b't001231343', b't001',
    b't00123134\n', b'r0010', b'T000000010', b'V0100', b''])
def test_a_garbled_line_is_not_a_frame(line):
    assert parse_line(line) is None
