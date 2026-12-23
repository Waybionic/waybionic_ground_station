"""The CAN gateway's node health after a lost reply, run on a computer."""

from pathlib import Path
import shutil
import subprocess

import pytest

SOURCE = (Path(__file__).resolve().parents[2] / 'waybionic_can' / 'arduino' / 'libraries'
          / 'WaybionicCan' / 'src')

# Drives one GatewayLogic (node 1, 50 ms reply timeout) from stdin. Each command starts with
# the time in ms and prints one line:
#   T read|enable     send that request      T health    print the node's health
#   T ack-read|ack-enable                    hand over that reply and print what it was
HARNESS = r"""
#include <cstdio>
#include <string>
#include "common/GatewayLogic.h"

using namespace waybionic;

int main()
{
  const uint16_t ids[] = {1};
  GatewayLogic gateway(ids, 1, 50);
  unsigned now;
  char word[16];
  while (std::scanf("%u %15s", &now, word) == 2) {
    const std::string command = word;
    Frame frame;
    if (command == "health") {
      std::printf("%s\n", nodeHealthName(gateway.health(1, now)));
    } else if (command == "read" || command == "enable") {
      if (!(command == "read" ? mks::readEncoder(1, frame) : mks::enable(1, true, frame))) {
        return 1;
      }
      gateway.noteSent(frame, now);
      std::printf("sent\n");
    } else {
      if (!(command == "ack-read" ? mks::encoderReply(1, 0, frame) :
        mks::statusReply(1, mks::kEnable, mks::kStatusOk, frame)))
      {
        return 1;
      }
      std::printf("%s\n", replyKindName(gateway.handleFrame(frame, now).kind));
    }
  }
  return 0;
}
"""


@pytest.fixture(scope='module')
def program(tmp_path_factory):
    compiler = shutil.which('g++') or shutil.which('c++')
    if compiler is None:
        pytest.skip('needs a C++ compiler')
    directory = tmp_path_factory.mktemp('gateway')
    (directory / 'harness.cpp').write_text(HARNESS, encoding='utf-8')
    subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(SOURCE),
                    str(directory / 'harness.cpp'), str(SOURCE / 'common' / 'GatewayLogic.cpp'),
                    str(SOURCE / 'common' / 'MksFrame.cpp'), '-o', str(directory / 'harness')],
                   check=True)
    return directory / 'harness'


def gateway(program, *commands):
    """Run commands against a fresh gateway; return one output line per command."""
    result = subprocess.run([str(program)], input='\n'.join(commands) + '\n',
                            capture_output=True, text=True, check=True)
    return result.stdout.splitlines()


def test_a_node_that_answers_again_is_online_after_a_lost_reply(program):
    out = gateway(program, '0 enable', '60 health',
                  '100 read', '101 ack-read', '102 health')
    assert out == ['sent', 'OFFLINE', 'sent', 'reply', 'ONLINE']


def test_a_restarted_node_comes_back_online_while_polled(program):
    # The node is down for both the poll and the enable, then answers every later poll.
    out = gateway(program, '0 read', '10 enable', '100 read', '101 ack-read',
                  '200 read', '201 ack-read', '202 health')
    assert out[-1] == 'ONLINE'


def test_a_newer_request_that_timed_out_still_counts(program):
    # The read's reply says nothing about the enable sent after it.
    out = gateway(program, '0 read', '10 enable', '70 ack-read', '71 health')
    assert out[-2:] == ['reply', 'OFFLINE']


def test_slow_replies_in_order_are_not_unexpected(program):
    out = gateway(program, '0 enable', '0 read', '80 ack-enable', '80 ack-read', '80 health')
    assert out[-3:] == ['reply', 'reply', 'ONLINE']


def test_an_older_request_within_its_timeout_is_kept(program):
    out = gateway(program, '0 enable', '10 read', '20 ack-read', '30 ack-enable')
    assert out[-2:] == ['reply', 'reply']
