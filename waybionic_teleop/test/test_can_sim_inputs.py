"""The C++ CAN tools refuse malformed input, and the gateway tracks a burst of commands."""

from pathlib import Path
import shutil
import subprocess
import sys

import pytest

CAN = Path(__file__).resolve().parents[2] / 'waybionic_can'
LIBRARY = CAN / 'arduino' / 'libraries' / 'WaybionicCan' / 'src'

# A burst of every command the gateway sends, then the node's reply to each, in order.
GATEWAY_BURST = r"""
#include <cstdio>
#include "common/GatewayLogic.h"

using namespace waybionic;

int main()
{
  const uint16_t ids[] = {2};
  Frame sent[7];
  mks::readEncoder(2, sent[0]);
  mks::setMode(2, mks::kModeSrVfoc, sent[1]);
  mks::setResponse(2, true, true, sent[2]);
  mks::setHeartbeat(2, 1000, sent[3]);
  mks::enable(2, true, sent[4]);
  mks::absoluteAxis(2, 100, 60, 2, sent[5]);
  mks::emergencyStop(2, sent[6]);

  GatewayLogic answering(ids, 1, 50);
  for (int i = 0; i < 7; ++i) {
    answering.noteSent(sent[i], i);
  }
  int replies = 0;
  for (int i = 0; i < 7; ++i) {
    // Only the code matters for the match, so the command's own frame serves as its reply.
    const ReplyEvent event = answering.handleFrame(sent[i], 10 + i);
    replies += event.kind == ReplyKind::kReply && event.latency_ms == 10;
  }

  GatewayLogic silent(ids, 1, 50);
  silent.noteSent(sent[0], 0);
  for (int i = 1; i < 7; ++i) {
    silent.noteSent(sent[i], 40);
  }
  std::printf("%d %u %d\n", replies, static_cast<unsigned>(answering.unexpectedReplies(2)),
    silent.health(2, 60) == NodeHealth::kOffline);
  return 0;
}
"""


@pytest.fixture(scope='module')
def build(tmp_path_factory):
    compiler = shutil.which('g++') or shutil.which('c++')
    if compiler is None:
        pytest.skip('needs a C++ compiler')
    directory = tmp_path_factory.mktemp('can_sim')

    def compile_program(name, *sources):
        program = directory / name
        subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(LIBRARY),
                        '-I', str(CAN), *map(str, sources), '-o', str(program)], check=True)
        return program
    return compile_program


def test_the_gateway_matches_a_burst_of_every_command(build, tmp_path):
    source = tmp_path / 'burst.cpp'
    source.write_text(GATEWAY_BURST, encoding='utf-8')
    program = build('burst', source, LIBRARY / 'common' / 'GatewayLogic.cpp',
                    LIBRARY / 'common' / 'MksFrame.cpp')
    result = subprocess.run([str(program)], capture_output=True, text=True, check=True)
    replies, unexpected, offline = result.stdout.split()
    assert (replies, unexpected) == ('7', '0')  # an unexpected reply means a duplicate node ID
    assert offline == '1'  # the first command's timeout still counts


def test_the_frame_tool_answers_err_to_hex_that_is_not_hex(build):
    program = build('mks_frame_tool', CAN / 'sim' / 'mks_frame_tool.cpp',
                    LIBRARY / 'common' / 'MksFrame.cpp')
    lines = ['parse 1 ZZ', 'parse 1 3Z32', 'parse 1 +1-1', 'encoder_value 00000000000G',
             'parse 1 3132', 'parse 1 f7F8', 'encoder_value ffffffffffff']
    result = subprocess.run([str(program)], input='\n'.join(lines), capture_output=True,
                            text=True)
    assert result.returncode == 0, result.stderr
    assert result.stdout.split('\n')[:-1] == ['ERR'] * 4 + ['31 ', 'F7 ', '-1']


@pytest.mark.skipif(not sys.platform.startswith('linux'), reason='needs SocketCAN headers')
def test_the_receiver_refuses_options_that_are_not_whole_numbers(build):
    program = build('receiver', CAN / 'sim' / 'receiver_main.cpp',
                    CAN / 'sim' / 'SocketCanTransport.cpp',
                    *(LIBRARY / 'common').glob('*.cpp'))

    def run(*options):
        # The interface does not exist, so accepted options end at opening it, with status 1.
        return subprocess.run([str(program), '--iface', 'wgs-none', *options],
                              capture_output=True, text=True, timeout=10)

    for options in (('--id', '2abc'), ('--id', ''), ('--id', '2', '--move-ms', 'abc'),
                    ('--id', '2', '--move-ms', '4294967296'),
                    ('--id', '2', '--reply-delay-ms', '2147483648'),
                    ('--id', '2', '--reply-delay-ms', '5s')):
        result = run(*options)
        assert result.returncode == 2, options
        assert 'usage: receiver' in result.stderr
    for options in (('--id', '2'), ('--id', '0x7FF', '--move-ms', '2147483647')):
        assert run(*options).returncode == 1, options
