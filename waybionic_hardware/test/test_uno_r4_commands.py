"""The four-servo sketch accepts only whole commands made of real numbers."""

from pathlib import Path
import shutil
import subprocess

import pytest

FIRMWARE = Path(__file__).resolve().parents[2] / 'firmware' / 'waybionic_uno_r4'

# With an argument, parses it as an angle and as a duration. Without one, feeds stdin to the
# line reader and prints each command it would run.
HARNESS = r"""
#include <cstdio>
#include "command_parser.h"

int main(int argc, char ** argv)
{
  if (argc > 1) {
    float angle;
    unsigned long duration;
    std::printf("%d %d\n", parseNumber(argv[1], angle), parseWholeNumber(argv[1], duration));
    return 0;
  }
  LineReader reader;
  for (int incoming; (incoming = std::getchar()) != EOF; ) {
    switch (reader.add(static_cast<char>(incoming))) {
      case LineReader::LINE: std::printf("%s\n", reader.line()); break;
      case LineReader::TOO_LONG: std::printf("too long\n"); break;
      case LineReader::NONE: break;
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
    directory = tmp_path_factory.mktemp('uno_r4_commands')
    (directory / 'harness.cpp').write_text(HARNESS, encoding='utf-8')
    path = directory / 'harness'
    subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror', '-I', str(FIRMWARE),
                    str(directory / 'harness.cpp'), '-o', str(path)], check=True)
    return str(path)


@pytest.mark.parametrize('text, angle, duration', [
    ('90.00', True, False),
    ('-12.5', True, False),
    ('3000', True, True),
    ('nan', False, False),
    ('inf', False, False),
    ('1e99', False, False),
    ('garbage', False, False),
    ('30MOVE', False, False),
    ('9O.0', False, False),
    ('-1', True, False),
    ('', False, False),
])
def test_only_whole_finite_numbers_are_accepted(program, text, angle, duration):
    result = subprocess.run([program, text], capture_output=True, text=True, check=True)
    assert result.stdout.split() == [str(int(angle)), str(int(duration))]


def test_the_tail_of_an_overlong_line_is_not_run_as_a_command(program):
    # After 128 characters the next one starts a valid MOVE.
    noise = 'x' * 128 + 'MOVE,0,0,90,0,300'
    result = subprocess.run([program], input=f'ID\r\n{noise}\nHOLD\n',
                            capture_output=True, text=True, check=True)
    assert result.stdout.splitlines() == ['ID', 'too long', 'HOLD']
