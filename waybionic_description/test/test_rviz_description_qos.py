"""The bringup RViz layouts must show the arm however late RViz starts."""

from pathlib import Path

import pytest
import yaml

RVIZ = Path(__file__).resolve().parents[2] / 'waybionic_bringup' / 'rviz'
LAYOUTS = sorted(RVIZ.glob('*.rviz'))


def load(path):
    return yaml.safe_load(path.read_text(encoding='utf-8'))


def test_the_layouts_are_found():
    assert {'waybionic.rviz', 'waybionic_unified.rviz'} <= {path.name for path in LAYOUTS}


@pytest.mark.parametrize('path', LAYOUTS, ids=lambda path: path.name)
def test_robot_model_receives_the_latched_description(path):
    models = [display for display in load(path)['Visualization Manager']['Displays']
              if display['Class'] == 'rviz_default_plugins/RobotModel']
    assert models
    for model in models:
        topic = model['Description Topic']
        # robot_state_publisher sends the description once, so a volatile subscriber that
        # connects afterwards never receives it.
        assert topic['Durability Policy'] == 'Transient Local'
        assert topic['Reliability Policy'] == 'Reliable'


@pytest.mark.parametrize('path', LAYOUTS, ids=lambda path: path.name)
def test_the_window_opens_on_the_first_screen(path):
    geometry = load(path)['Window Geometry']
    assert (geometry['X'], geometry['Y']) == (0, 0)
