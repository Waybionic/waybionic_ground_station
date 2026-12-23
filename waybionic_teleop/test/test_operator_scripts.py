"""The operator scripts can be started as documented and do not hide a failure."""

import os
from pathlib import Path
import shutil
import subprocess
import sys

import pytest

REPOSITORY = Path(__file__).resolve().parents[2]
SCRIPTS = REPOSITORY / 'scripts'
SHELL_SCRIPTS = sorted([*SCRIPTS.glob('*.sh'),
                        *(REPOSITORY / 'waybionic_can' / 'scripts').glob('*.sh')])
needs_linux = pytest.mark.skipif(sys.platform == 'win32', reason='needs a Linux shell')


@needs_linux
@pytest.mark.parametrize('script', SHELL_SCRIPTS, ids=lambda script: script.name)
def test_shell_scripts_are_executable(script):
    # A symlink install links to the source, and ros2 run only finds executable files.
    assert os.access(script, os.X_OK)


@pytest.fixture
def setup_vcan(tmp_path):
    """Run setup_vcan.sh with stand-ins for sudo, modprobe and ip that log what ip was asked."""
    def run(ip):
        tools = tmp_path / 'bin'
        tools.mkdir()
        calls = tmp_path / 'calls'
        for name, body in (('sudo', '"$@"'), ('modprobe', ''),
                           ('ip', f'echo "$*" >> "{calls}"\n{ip}')):
            (tools / name).write_text(f'#!/bin/bash\n{body}\n', encoding='utf-8')
            (tools / name).chmod(0o755)
        result = subprocess.run(
            ['bash', str(SCRIPTS / 'setup_vcan.sh')], capture_output=True, text=True, timeout=30,
            encoding='utf-8',
            env=dict(os.environ, PATH=f'{tools}{os.pathsep}{os.environ["PATH"]}'))
        return result, calls.read_text('utf-8').splitlines()
    return run


@needs_linux
def test_setup_vcan_says_why_the_link_was_not_created(setup_vcan):
    result, calls = setup_vcan(
        '[[ $2 == add ]] && echo "RTNETLINK answers: Operation not permitted" >&2\nexit 1')
    assert result.returncode != 0
    assert 'Operation not permitted' in result.stderr
    assert 'link set up vcan0' not in calls


@needs_linux
def test_setup_vcan_keeps_an_existing_link(setup_vcan):
    result, calls = setup_vcan('[[ $2 != add ]]')
    assert result.returncode == 0, result.stderr
    assert calls[-1] == 'link set up vcan0'


@pytest.mark.skipif(sys.platform != 'win32', reason='needs cmd.exe')
@pytest.mark.parametrize('code, pauses', [(0, False), (1, True), (-1073741819, True)])
def test_windows_demo_stays_open_after_every_failure(tmp_path, code, pauses):
    shutil.copy(SCRIPTS / 'windows-demo.cmd', tmp_path)
    (tmp_path / 'windows-demo.ps1').write_text(f'exit {code}\n', encoding='utf-8')
    result = subprocess.run(['cmd', '/d', '/c', str(tmp_path / 'windows-demo.cmd')],
                            stdin=subprocess.DEVNULL, capture_output=True, timeout=30)
    # pause prints its prompt, in the language of Windows, and nothing else prints.
    assert bool(result.stdout.strip()) is pauses
