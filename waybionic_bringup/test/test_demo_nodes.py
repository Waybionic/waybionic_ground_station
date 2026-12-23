"""The demo helpers refuse unusable settings and survive an unusable robot model."""

import importlib.util
import math
from pathlib import Path

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'


def load(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


CAMERA_FOLLOWER, JOINT_DEMO = load('camera_follower'), load('joint_demo')

JOINT = """
  <joint name="{name}" type="revolute">
    <parent link="base"/><child link="{name}_link"/>
    <axis xyz="{axis}"/><limit lower="{lower}" upper="1.0" effort="1" velocity="1"/>
  </joint>"""


def robot(name='shoulder', axis='0 0 1', lower='-1.0'):
    return String(data='<robot name="arm">'
                  + JOINT.format(name=name, axis=axis, lower=lower) + '</robot>')


@pytest.fixture
def make(monkeypatch):
    """Create nodes that other tests cannot discover."""
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    context = rclpy.Context()
    rclpy.init(context=context)
    nodes = []

    def factory(node_class, **parameters):
        node = node_class(context=context, parameter_overrides=[
            Parameter(name, value=value) for name, value in parameters.items()])
        nodes.append(node)
        return node

    yield factory
    for node in nodes:
        node.destroy_node()
    rclpy.try_shutdown(context=context)


@pytest.mark.parametrize('name, value', [
    ('rate_hz', 0.0), ('rate_hz', -1.0), ('rate_hz', math.nan), ('rate_hz', math.inf),
    ('smoothing_s', -0.1), ('smoothing_s', math.nan), ('tool_weight', math.nan),
    ('default_focus', [0.0, 0.1]), ('default_focus', [0.0, 0.1, math.inf])])
def test_camera_follower_names_the_setting_it_refuses(make, name, value):
    with pytest.raises(ValueError, match=name):
        make(CAMERA_FOLLOWER.CameraFollower, **{name: value})


@pytest.mark.parametrize('smoothing, reached', [(0.0, 1.0), (0.25, 0.0645)])
def test_the_view_moves_to_the_tool_by_the_smoothing(make, monkeypatch, smoothing, reached):
    node = make(CAMERA_FOLLOWER.CameraFollower, smoothing_s=smoothing, tool_weight=1.0,
                default_focus=[0.0, 0.0, 0.0])
    monkeypatch.setattr(node, 'position', lambda frame: (1.0, 2.0, 3.0))
    sent = []
    monkeypatch.setattr(node.broadcaster, 'sendTransform', sent.append)
    node.update()
    offset = sent[0].transform.translation
    assert (offset.x, offset.y, offset.z) == pytest.approx(
        (reached, 2 * reached, 3 * reached), abs=1e-3)


@pytest.mark.parametrize('name, value', [
    ('speed_deg_s', 0.0), ('speed_deg_s', -30.0), ('speed_deg_s', math.nan),
    ('speed_deg_s', math.inf), ('amplitude_fraction', 1.5), ('amplitude_fraction', -0.5),
    ('amplitude_fraction', math.nan), ('dwell_s', -1.0), ('dwell_s', math.nan)])
def test_joint_demo_names_the_setting_it_refuses(make, name, value):
    with pytest.raises(ValueError, match=name):
        make(JOINT_DEMO.JointDemo, **{name: value})


@pytest.mark.parametrize('bad', [
    String(data=''),
    String(data='<robot'),
    String(data='<robot><joint name="elbow" type="revolute"/></robot>'),
    robot('elbow', axis='0 0 0'),
    robot('elbow', axis='0 1'),
    robot('elbow', axis='0 nan 1'),
    robot('elbow', lower='nan'),
    robot('elbow', lower='low'),
])
def test_a_model_that_cannot_be_read_leaves_the_demo_running(make, bad):
    node = make(JOINT_DEMO.JointDemo)
    node.load(robot())
    for _ in range(5):
        node.step()
    before = dict(node.positions)
    assert before['shoulder'] > 0.0
    node.load(bad)
    assert node.positions == before
    node.step()
    assert node.positions['shoulder'] > before['shoulder']


def test_a_new_model_gets_its_own_whole_dwell(make):
    # So fast that every move takes one step.
    node = make(JOINT_DEMO.JointDemo, speed_deg_s=36000.0, dwell_s=0.5)

    def steps_at_the_first_target():
        while node.plan[node.step_index][0] != 'dwell':
            node.step()
        count = 0
        while node.plan[node.step_index][0] == 'dwell':
            node.step()
            count += 1
        return count

    node.load(robot())
    whole = steps_at_the_first_target()
    node.load(robot())
    while node.plan[node.step_index][0] != 'dwell':
        node.step()
    for _ in range(whole // 2):
        node.step()
    node.load(robot('elbow'))
    assert steps_at_the_first_target() == whole
