# Copyright 2026 Waybionic
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from unittest.mock import patch

from rclpy.executors import ExternalShutdownException

from waybionic_control.node import mock_drives


def test_main_closes_the_bus_and_ends_quietly():
    with patch.object(mock_drives, 'rclpy') as rclpy, \
            patch.object(mock_drives, 'MockDrivesNode') as node:
        rclpy.spin.side_effect = ExternalShutdownException
        mock_drives.main()
    node.return_value.bus.shutdown.assert_called_once()
    node.return_value.destroy_node.assert_called_once()
