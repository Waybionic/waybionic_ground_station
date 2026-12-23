"""The diagnostics CLI ends without a traceback when ROS is shut down under it."""

from unittest.mock import patch

import pytest
from rclpy.executors import ExternalShutdownException

from waybionic_diagnostics import cli


@pytest.mark.parametrize('arguments, run', [([], 'run_snapshot'), (['--watch'], 'run_watch')])
def test_main_cleans_up_quietly(arguments, run):
    with patch.object(cli, 'rclpy'), patch.object(cli, 'DiagnosticsCliNode') as node, \
            patch.object(cli, run, side_effect=ExternalShutdownException):
        cli.main(arguments)
    node.return_value.destroy_node.assert_called_once()
