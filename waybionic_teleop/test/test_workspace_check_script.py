"""The workspace check parses the URDF whatever the clone's folder is called."""

import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

SCRIPT = Path(__file__).resolve().parents[2] / 'scripts' / 'check_waybionic_ws.sh'


@pytest.mark.skipif(sys.platform == 'win32', reason='needs a Linux shell')
@pytest.mark.parametrize('clone', ['waybionic_ground_station', 'ground station'])
def test_the_urdf_is_found_in_any_clone_folder(tmp_path, clone):
    repository = tmp_path / 'ws' / 'src' / clone
    (repository / 'scripts').mkdir(parents=True)
    shutil.copy(SCRIPT, repository / 'scripts')
    urdf = repository / 'urdf' / 'waybionic_placeholder.urdf'
    urdf.parent.mkdir()
    urdf.write_text('<robot name="test"/>', encoding='utf-8')

    # Stand-ins for the ROS tools; xacro records the arguments it was given, one per line.
    tools = tmp_path / 'bin'
    tools.mkdir()
    for name, body in (('rosdep', ''), ('colcon', ''),
                       ('xacro', 'printf "%s\\n" "$@" > "$XACRO_ARGUMENTS"')):
        (tools / name).write_text(f'#!/bin/bash\n{body}\n', encoding='utf-8')
        (tools / name).chmod(0o755)
    no_source = tmp_path / 'no_source.sh'
    no_source.write_text('source() { :; }\n', encoding='utf-8')
    arguments = tmp_path / 'arguments'

    environment = dict(os.environ, BASH_ENV=str(no_source), XACRO_ARGUMENTS=str(arguments),
                       PATH=f'{tools}{os.pathsep}{os.environ["PATH"]}')
    subprocess.run(['bash', str(repository / 'scripts' / SCRIPT.name)], env=environment,
                   check=True, capture_output=True, timeout=30)
    assert arguments.read_text('utf-8').splitlines() == [
        f'src/{clone}/urdf/waybionic_placeholder.urdf']
