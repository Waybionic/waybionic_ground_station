import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest


LAUNCH = (
    Path(__file__).resolve().parents[1]
    / "launch"
    / "temporary_diagnostics_publisher.launch.py"
)
SPEC = importlib.util.spec_from_file_location("temporary_diagnostics_launch", LAUNCH)
module = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(module)


@pytest.mark.parametrize("rate", ["1", "2.5"])
def test_publish_rate_is_always_a_double(rate):
    context = LaunchContext()
    context.launch_configurations.update(
        {"mode": "healthy", "topic": "/diagnostics", "publish_rate_hz": rate}
    )
    (node,) = [
        entity
        for entity in module.generate_launch_description().entities
        if isinstance(entity, Node)
    ]
    (parameters,) = evaluate_parameters(context, node._Node__parameters)
    # The node declares a double and refuses an integer.
    assert isinstance(parameters["publish_rate_hz"], float)
    assert parameters["publish_rate_hz"] == float(rate)
