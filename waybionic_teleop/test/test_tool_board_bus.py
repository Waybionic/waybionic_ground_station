"""The tool board's sketch on the arm's CAN bus: its bitrate and the broadcast emergency stop."""

from pathlib import Path
import re
import shutil
import subprocess

import pytest
import yaml

from waybionic_teleop import mks_can

REPOSITORY = Path(__file__).resolve().parents[2]
FIRMWARE = REPOSITORY / 'firmware' / 'tool_board'
MOTOR_IDS = (7, 8, 9, 10)

ARDUINO = r"""
#pragma once
#include <cstdint>
#define OUTPUT 1
#define LOW 0
#define HIGH 1
inline uint32_t now_ms = 0;
inline uint32_t millis() {return now_ms;}
inline void delay(uint32_t ms) {now_ms += ms;}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
struct FakeSerial
{
  void begin(long) {}
  template<typename T> void print(T) {}
  template<typename T> void println(T) {}
};
inline FakeSerial Serial;
"""

ARDUINO_CAN = r"""
#pragma once
#include <algorithm>
#include <deque>
#include <vector>
#include "Arduino.h"
enum class CanBitRate { BR_125k, BR_250k, BR_500k, BR_1000k };
inline uint32_t CanStandardId(uint32_t id) {return id;}
struct CanMsg
{
  CanMsg(uint32_t can_id, uint8_t length, const uint8_t * bytes)
  : id(can_id), data_length(length) {std::copy(bytes, bytes + length, data);}
  bool isStandardId() const {return true;}
  uint32_t getStandardId() const {return id;}
  uint32_t id;
  uint8_t data_length;
  uint8_t data[8] = {};
};
struct FakeCan
{
  std::deque<CanMsg> received;
  std::vector<CanMsg> sent;
  bool begin(CanBitRate) {return true;}
  size_t available() {return received.size();}
  CanMsg read() {CanMsg message = received.front(); received.pop_front(); return message;}
  int write(const CanMsg & message) {sent.push_back(message); return 1;}
};
inline FakeCan CAN;
"""

ACCEL_STEPPER = r"""
#pragma once
#include "Arduino.h"
class AccelStepper
{
public:
  enum { DRIVER = 1 };
  AccelStepper(int, int, int) {}
  void setPinsInverted(bool, bool, bool) {}
  void setMinPulseWidth(int) {}
  void setMaxSpeed(float value) {max_speed_ = value;}
  void setAcceleration(float) {}
  void moveTo(long goal) {target_ = goal;}
  void stop() {target_ = position_;}
  float speed() {return direction() * max_speed_;}
  bool run() {position_ += direction(); return position_ != target_;}
  void setCurrentPosition(long value) {position_ = target_ = value;}
  long currentPosition() {return position_;}
  long targetPosition() {return target_;}
  long distanceToGo() {return target_ - position_;}

private:
  int direction() const {return (target_ > position_) - (target_ < position_);}
  long position_ = 0;
  long target_ = 0;
  float max_speed_ = 0.0f;
};
"""

# Runs the real sketch from stdin:
#   frame ID HEX   put a frame on the bus, run loop() once and print the replies, or -
#   run N          run loop() N times and print the replies, or -
#   state          print each motor's position and whether it is enabled
HARNESS = r"""
#include <cstdio>
#include <cstring>
#include "tool_board.ino"

static void print_sent()
{
  if (CAN.sent.empty()) {
    std::printf("-");
  }
  for (const CanMsg & message : CAN.sent) {
    std::printf("%u#", message.id);
    for (uint8_t i = 0; i < message.data_length; ++i) {
      std::printf("%02X", message.data[i]);
    }
    std::printf(" ");
  }
  std::printf("\n");
  CAN.sent.clear();
}

int main()
{
  setup();
  char command[16];
  while (std::scanf("%15s", command) == 1) {
    if (std::strcmp(command, "frame") == 0) {
      unsigned id;
      char hex[32];
      if (std::scanf("%u %31s", &id, hex) != 2) {
        return 1;
      }
      uint8_t data[8];
      const size_t size = std::strlen(hex) / 2;
      for (size_t i = 0; i < size && i < 8; ++i) {
        if (std::sscanf(hex + 2 * i, "%2hhx", &data[i]) != 1) {
          return 1;
        }
      }
      CAN.received.push_back(CanMsg(id, static_cast<uint8_t>(size), data));
      loop();
      print_sent();
    } else if (std::strcmp(command, "run") == 0) {
      int count;
      if (std::scanf("%d", &count) != 1) {
        return 1;
      }
      for (int i = 0; i < count; ++i) {
        loop();
      }
      print_sent();
    } else {
      for (int i = 0; i < MOTORS; ++i) {
        std::printf("%ld:%d ", steppers[i].currentPosition(), motors[i].enabled());
      }
      std::printf("\n");
    }
  }
  return 0;
}
"""


@pytest.fixture(scope='module')
def board(tmp_path_factory):
    compiler = shutil.which('g++') or shutil.which('c++')
    if compiler is None:
        pytest.skip('needs a C++ compiler')
    directory = tmp_path_factory.mktemp('tool_board')
    for name, text in (('Arduino.h', ARDUINO), ('Arduino_CAN.h', ARDUINO_CAN),
                       ('AccelStepper.h', ACCEL_STEPPER), ('harness.cpp', HARNESS)):
        (directory / name).write_text(text, encoding='utf-8')
    subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(directory),
                    '-I', str(FIRMWARE), str(directory / 'harness.cpp'),
                    '-o', str(directory / 'harness')], check=True)

    def run(*commands):
        result = subprocess.run([str(directory / 'harness')], input='\n'.join(commands),
                                capture_output=True, text=True, check=True, timeout=10)
        return [line.strip() for line in result.stdout.splitlines()]
    return run


def frame(can_id, data):
    return f'frame {can_id} {bytes(data).hex()}'


def all_moving():
    commands = []
    for can_id in MOTOR_IDS:
        commands += [frame(can_id, mks_can.set_mode(can_id)),
                     frame(can_id, mks_can.enable(can_id)),
                     frame(can_id, mks_can.absolute_axis(can_id, 8192, 30, 0))]
    return commands + ['run 100', 'state']


def positions(state):
    return [int(motor.split(':')[0]) for motor in state.split()]


def test_the_broadcast_emergency_stop_stops_every_motor_without_a_reply(board):
    stop = frame(mks_can.BROADCAST_ID, mks_can.emergency_stop(mks_can.BROADCAST_ID))
    *_, moving, reply, stopped, later, after = board(*all_moving(), stop, 'state', 'run 500',
                                                     'state')
    assert all(position > 0 for position in positions(moving))
    assert reply == '-'  # four replies to one frame would only add load to the bus
    assert later == '-'  # a stopped move never reports that it finished
    assert after == stopped
    assert [motor.split(':')[1] for motor in after.split()] == ['1'] * 4  # still holding


@pytest.mark.parametrize('data', [
    b'\xf7\xf8',  # wrong checksum
    mks_can.enable(mks_can.BROADCAST_ID, False),
    mks_can.set_zero(mks_can.BROADCAST_ID),
], ids=['bad checksum', 'disable', 'zero'])
def test_no_other_broadcast_frame_does_anything(board, data):
    *_, moving, reply, after = board(*all_moving(), frame(mks_can.BROADCAST_ID, data), 'state')
    assert reply == '-'
    # The one loop() that took the frame also stepped each motor once.
    assert positions(after) == [position + 1 for position in positions(moving)]
    assert [motor.split(':')[1] for motor in after.split()] == ['1'] * 4


def test_the_board_runs_can_at_the_arm_bus_bitrate():
    config = yaml.safe_load(
        (REPOSITORY / 'waybionic_teleop' / 'config' / 'arm_drives.yaml').read_text('utf-8'))
    parameters = next(iter(config.values()))['ros__parameters']
    sketch = (FIRMWARE / 'tool_board.ino').read_text('utf-8')
    kilobits = int(re.search(r'^#define CAN_BITRATE CanBitRate::BR_(\d+)k$', sketch, re.M)[1])
    assert kilobits * 1000 == parameters['bitrate']
