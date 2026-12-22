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

import struct
import time
import unittest
from unittest.mock import MagicMock, patch

import can
from diagnostic_msgs.msg import DiagnosticStatus
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from waybionic_control.node.can_host import CanHostNode
from waybionic_control.node.mock_drives import MockDrivesNode
from waybionic_control.protocol import codec


class TestCanControlLogic(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.bus_patcher = patch('can.interface.Bus')
        self.mock_bus = self.bus_patcher.start()
        self.node = CanHostNode()

    def tearDown(self):
        self.node.destroy_node()
        self.bus_patcher.stop()

    def test_codec_packing(self):
        cmd_data = codec.encode_target_command(1.5, -0.5)
        self.assertEqual(len(cmd_data), 8)
        pos, vel = codec.decode_target_command(cmd_data)
        self.assertAlmostEqual(pos, 1.5, places=4)
        self.assertAlmostEqual(vel, -0.5, places=4)

        state_data = codec.encode_joint_state(3.14, 0.0, 1, 0xAA)
        self.assertEqual(len(state_data), 10)
        p, v, h, f = codec.decode_joint_state(state_data)
        self.assertEqual(f, 0xAA)

    def test_incomplete_command_rejected(self):
        js = JointState()
        js.name = ['joint_1']
        js.position = []

        self.node.command_callback(js)
        self.node.bus.send.assert_not_called()

        msg_with_pos = JointState()
        msg_with_pos.name = ['joint_1']
        msg_with_pos.position = [1.5]
        self.node.command_callback(msg_with_pos)
        self.node.bus.send.assert_called_once()

    def test_invalid_mappings(self):
        msg = can.Message(
            arbitration_id=0x999, data=b'\x00\x00', is_extended_id=False)
        self.node.bus.recv.side_effect = [msg, None]

        last_seen = dict(self.node.last_seen)

        try:
            self.node.read_bus()
        except Exception as e:
            self.fail(f'Node crashed on invalid mapping: {e}')
        self.assertEqual(self.node.last_seen, last_seen)

    def test_short_payloads(self):
        with self.assertRaises(ValueError):
            codec.decode_target_command(b'\x00' * 7)

        with self.assertRaises(ValueError):
            codec.decode_joint_state(b'\x00' * 9)

    def test_non_finite_values_rejected(self):
        with self.assertRaises(ValueError):
            codec.encode_target_command(float('nan'), 0.0)
        with self.assertRaises(ValueError):
            codec.encode_joint_state(0.0, float('inf'), 1, 0)

        bad_cmd = struct.pack('<ff', float('nan'), 0.0)
        with self.assertRaises(ValueError):
            codec.decode_target_command(bad_cmd)

        bad_state = struct.pack('<ffBB', 0.0, float('-inf'), 1, 0)
        with self.assertRaises(ValueError):
            codec.decode_joint_state(bad_state)

    def test_six_node_configuration_and_stale_detection(self):
        self.assertEqual(len(self.node.last_seen), 6)

        self.node.last_seen[1] = time.monotonic()
        self.node.last_seen[2] = time.monotonic() - 10.0

        self.node.diag_pub.publish = MagicMock()

        self.node.publish_diagnostics()

        self.node.diag_pub.publish.assert_called_once()
        published_msg = self.node.diag_pub.publish.call_args[0][0]
        statuses = {s.hardware_id: s for s in published_msg.status}

        self.assertEqual(statuses['joint_1'].level, DiagnosticStatus.OK)
        self.assertEqual(statuses['joint_1'].message, 'OK')

        self.assertEqual(statuses['joint_2'].level, DiagnosticStatus.STALE)
        self.assertEqual(statuses['joint_2'].message, 'STALE (No heartbeat)')

    def test_health_zero_reports_error(self):
        self.node.last_seen[3] = time.monotonic()
        self.node.healths[3] = 0
        self.node.faults[3] = 0

        self.node.diag_pub.publish = MagicMock()
        self.node.publish_diagnostics()

        published_msg = self.node.diag_pub.publish.call_args[0][0]
        statuses = {s.hardware_id: s for s in published_msg.status}

        self.assertEqual(statuses['joint_3'].level, DiagnosticStatus.ERROR)
        self.assertEqual(statuses['joint_3'].message, 'UNHEALTHY (health=0, no fault code)')

    def test_health_byte_preserved_from_bus(self):
        state = codec.encode_joint_state(1.0, 0.0, 0, 0)
        msg = can.Message(
            arbitration_id=codec.STATE_BASE_ID + 3,
            data=state,
            is_extended_id=False)
        self.node.bus.recv.side_effect = [msg, None]

        self.node.read_bus()

        self.assertEqual(self.node.healths[3], 0)

    def test_non_finite_feedback_leaves_state_unchanged(self):
        self.node.last_seen[2] = 0.0
        self.node.faults[2] = 0x11
        self.node.healths[2] = 1

        bad_state = struct.pack('<ffBB', float('nan'), 0.0, 1, 0)
        bad_msg = can.Message(
            arbitration_id=codec.STATE_BASE_ID + 2,
            data=bad_state,
            is_extended_id=False)
        self.node.bus.recv.side_effect = [bad_msg, None]
        self.node.joint_pub.publish = MagicMock()

        self.node.read_bus()

        self.assertEqual(self.node.last_seen[2], 0.0)
        self.assertEqual(self.node.faults[2], 0x11)
        self.assertEqual(self.node.healths[2], 1)
        self.node.joint_pub.publish.assert_not_called()

        good_state = codec.encode_joint_state(1.25, 0.5, 0, 0x22)
        good_msg = can.Message(
            arbitration_id=codec.STATE_BASE_ID + 2,
            data=good_state,
            is_extended_id=False)
        self.node.bus.recv.side_effect = [good_msg, None]

        self.node.read_bus()

        self.assertGreater(self.node.last_seen[2], 0.0)
        self.assertEqual(self.node.faults[2], 0x22)
        self.assertEqual(self.node.healths[2], 0)
        self.node.joint_pub.publish.assert_called_once()

    def test_non_finite_command_rejected_then_valid_accepted(self):
        bad = JointState()
        bad.name = ['joint_1']
        bad.position = [float('nan')]

        self.node.command_callback(bad)
        self.node.bus.send.assert_not_called()

        good = JointState()
        good.name = ['joint_1']
        good.position = [0.75]

        self.node.command_callback(good)
        self.node.bus.send.assert_called_once()

    def test_float32_overflow_rejected_then_valid_accepted(self):
        with self.assertRaises(ValueError):
            codec.encode_target_command(1e40, 0.0)
        with self.assertRaises(ValueError):
            codec.encode_joint_state(0.0, -1e40, 1, 0)

        huge = JointState()
        huge.name = ['joint_1']
        huge.position = [1e40]

        try:
            self.node.command_callback(huge)
        except OverflowError:
            self.fail('OverflowError escaped command_callback')
        self.node.bus.send.assert_not_called()

        good_cmd = JointState()
        good_cmd.name = ['joint_1']
        good_cmd.position = [1.5]
        self.node.command_callback(good_cmd)
        self.node.bus.send.assert_called_once()

    def test_float32_boundary_accepted(self):
        data = codec.encode_target_command(codec.FLOAT32_MAX, -codec.FLOAT32_MAX)
        self.assertEqual(len(data), 8)

    def test_socketcan_failure_degrades_node(self):
        self.bus_patcher.stop()
        with patch('can.interface.Bus', side_effect=OSError('No such device')):
            node = CanHostNode()
        self.mock_bus = self.bus_patcher.start()

        try:
            self.assertIsNone(node.bus)
            node.diag_pub.publish = MagicMock()
            node.publish_diagnostics()

            published = node.diag_pub.publish.call_args[0][0]
            link = [s for s in published.status
                    if s.name == 'can.bus: Link Status'][0]
            self.assertEqual(link.level, DiagnosticStatus.ERROR)
            self.assertIn('DOWN', link.message)

            js = JointState()
            js.name = ['joint_1']
            js.position = [1.5]
            node.command_callback(js)
            node.read_bus()
        finally:
            node.destroy_node()

    def _link_status(self):
        self.node.diag_pub.publish = MagicMock()
        self.node.publish_diagnostics()
        published = self.node.diag_pub.publish.call_args[0][0]
        return [s for s in published.status if s.name == 'can.bus: Link Status'][0]

    def test_a_receive_failure_is_reported_until_a_frame_arrives(self):
        self.node.bus.recv.side_effect = can.CanOperationError('Network is down')
        self.node.read_bus()
        link = self._link_status()
        self.assertEqual(link.level, DiagnosticStatus.ERROR)
        self.assertIn('Network is down', link.message)

        self.node.bus.recv.side_effect = [
            can.Message(arbitration_id=codec.STATE_BASE_ID + 1,
                        data=codec.encode_joint_state(0.0, 0.0, 1, 0),
                        is_extended_id=False), None]
        self.node.read_bus()
        self.assertEqual(self._link_status().level, DiagnosticStatus.OK)

    def test_a_send_failure_is_reported(self):
        self.node.bus.send.side_effect = OSError('No buffer space available')
        self.node.command_callback(JointState(name=['joint_1'], position=[0.5]))
        self.assertEqual(self._link_status().level, DiagnosticStatus.ERROR)

    def test_extended_remote_and_error_frames_are_not_drive_states(self):
        last_seen = dict(self.node.last_seen)
        self.node.bus.recv.side_effect = [
            can.Message(arbitration_id=codec.STATE_BASE_ID + 1,
                        data=codec.encode_joint_state(0.0, 0.0, 1, 0), **flags)
            for flags in ({'is_extended_id': True},
                          {'is_extended_id': False, 'is_error_frame': True},
                          {'is_extended_id': False, 'is_remote_frame': True})] + [None]
        self.node.read_bus()
        self.assertEqual(self.node.last_seen, last_seen)

    def test_a_silent_drive_goes_stale_after_the_clock_is_set_back(self):
        self.node.bus.recv.side_effect = [
            can.Message(arbitration_id=codec.STATE_BASE_ID + 1,
                        data=codec.encode_joint_state(0.0, 0.0, 1, 0),
                        is_extended_id=False), None]
        self.node.read_bus()
        self.node.diag_pub.publish = MagicMock()
        wall, steady = time.time(), time.monotonic()
        with patch('waybionic_control.node.can_host.time.time',
                   return_value=wall - 3600.0), \
                patch('waybionic_control.node.can_host.time.monotonic',
                      return_value=steady + 10.0):
            self.node.publish_diagnostics()
        statuses = {s.hardware_id: s
                    for s in self.node.diag_pub.publish.call_args[0][0].status}
        self.assertEqual(statuses['joint_1'].level, DiagnosticStatus.STALE)

    def test_explicit_udp_transport_selected(self):
        node = CanHostNode(parameter_overrides=[
            Parameter('transport', Parameter.Type.STRING, 'udp_multicast')])
        try:
            self.assertEqual(
                self.mock_bus.call_args.kwargs['bustype'], 'udp_multicast')
            node.diag_pub.publish = MagicMock()
            node.publish_diagnostics()

            published = node.diag_pub.publish.call_args[0][0]
            link = [s for s in published.status
                    if s.name == 'can.bus: Link Status'][0]
            self.assertEqual(link.level, DiagnosticStatus.OK)
            self.assertIn('udp_multicast', link.message)
        finally:
            node.destroy_node()

    def test_fault_and_stale_recovery(self):
        self.node.diag_pub.publish = MagicMock()

        self.node.last_seen[4] = time.monotonic() - 10.0
        self.node.publish_diagnostics()
        statuses = {s.hardware_id: s
                    for s in self.node.diag_pub.publish.call_args[0][0].status}
        self.assertEqual(statuses['joint_4'].level, DiagnosticStatus.STALE)
        self.assertEqual(statuses['joint_4'].message, 'STALE (No heartbeat)')

        faulted = codec.encode_joint_state(0.5, 0.0, 1, 0xAA)
        self.node.bus.recv.side_effect = [
            can.Message(arbitration_id=codec.STATE_BASE_ID + 4,
                        data=faulted, is_extended_id=False), None]
        self.node.read_bus()
        self.node.publish_diagnostics()
        statuses = {s.hardware_id: s
                    for s in self.node.diag_pub.publish.call_args[0][0].status}
        self.assertEqual(statuses['joint_4'].level, DiagnosticStatus.ERROR)
        self.assertIn('HARDWARE FAULT', statuses['joint_4'].message)

        healthy = codec.encode_joint_state(0.5, 0.0, 1, 0)
        self.node.bus.recv.side_effect = [
            can.Message(arbitration_id=codec.STATE_BASE_ID + 4,
                        data=healthy, is_extended_id=False), None]
        self.node.read_bus()
        self.node.publish_diagnostics()
        statuses = {s.hardware_id: s
                    for s in self.node.diag_pub.publish.call_args[0][0].status}
        self.assertEqual(statuses['joint_4'].level, DiagnosticStatus.OK)
        self.assertEqual(statuses['joint_4'].message, 'OK')

    def test_mock_drives_explicit_transport(self):
        node = MockDrivesNode(parameter_overrides=[
            Parameter('transport', Parameter.Type.STRING, 'udp_multicast')])
        try:
            self.assertEqual(
                self.mock_bus.call_args.kwargs['bustype'], 'udp_multicast')
        finally:
            node.destroy_node()

        self.bus_patcher.stop()
        with patch('can.interface.Bus', side_effect=OSError('No such device')):
            degraded = MockDrivesNode()
        self.mock_bus = self.bus_patcher.start()
        try:
            self.assertIsNone(degraded.bus)
            degraded.timer_callback()
        finally:
            degraded.destroy_node()

    def test_mock_drive_health_fault_parameter_applies_and_clears(self):
        node = MockDrivesNode(parameter_overrides=[
            Parameter('transport', Parameter.Type.STRING, 'udp_multicast'),
            Parameter('simulate_faults', Parameter.Type.BOOL, False),
        ])
        node.test_health_fault_publisher.publish = MagicMock()
        try:
            for fault in MockDrivesNode.TEST_HEALTH_FAULTS:
                result = node.set_parameters([Parameter(
                    'test_health_fault', Parameter.Type.STRING, f'3:{fault}')])[0]
                self.assertTrue(result.successful, result.reason)
                self.assertEqual(node.test_health_faults[3], fault)
                self.assertEqual(
                    node.test_health_fault_publisher.publish.call_args.args[0].message,
                    fault)

            clear = node.set_parameters([Parameter(
                'test_health_fault', Parameter.Type.STRING, 'none')])[0]
            self.assertTrue(clear.successful, clear.reason)
            self.assertIsNone(node.test_health_faults[3])
            self.assertIsNone(node.active_test_health_fault)
            self.assertEqual(
                node.test_health_fault_publisher.publish.call_args.args[0].message,
                'none')
        finally:
            node.destroy_node()

    def test_mock_drive_health_fault_parameter_rejects_invalid_values(self):
        node = MockDrivesNode(parameter_overrides=[
            Parameter('transport', Parameter.Type.STRING, 'udp_multicast')])
        try:
            for value in ('7:stalled', '2:unknown', 'not-a-fault'):
                with self.subTest(value=value):
                    result = node.set_parameters([Parameter(
                        'test_health_fault', Parameter.Type.STRING, value)])[0]
                    self.assertFalse(result.successful)
            self.assertEqual(node.test_health_faults, {})
        finally:
            node.destroy_node()

    def test_runtime_fault_trigger_changes_selected_mock_drive_and_clears(self):
        node = MockDrivesNode(parameter_overrides=[
            Parameter('transport', Parameter.Type.STRING, 'udp_multicast'),
            Parameter('simulate_faults', Parameter.Type.BOOL, False),
        ])
        node.bus.recv.return_value = None
        node.targets[2] = 1.0
        node.targets[3] = 1.0
        try:
            result = node.set_parameters([Parameter(
                'test_health_fault', Parameter.Type.STRING, '2:stalled')])[0]
            self.assertTrue(result.successful, result.reason)
            node.timer_callback()
            self.assertEqual(node.positions[2], 0.0)
            self.assertEqual(node.positions[3], 0.5)

            result = node.set_parameters([Parameter(
                'test_health_fault', Parameter.Type.STRING, '3:not_responding')])[0]
            self.assertTrue(result.successful, result.reason)
            self.assertIsNone(node.test_health_faults[2])
            node.bus.send.reset_mock()
            node.timer_callback()
            sent_ids = [call.args[0].arbitration_id
                        for call in node.bus.send.call_args_list]
            self.assertNotIn(codec.STATE_BASE_ID + 3, sent_ids)

            result = node.set_parameters([Parameter(
                'test_health_fault', Parameter.Type.STRING, '3:disabled')])[0]
            self.assertTrue(result.successful, result.reason)
            node.timer_callback()
            self.assertFalse(node.enabled[3])
            self.assertIn(codec.STATE_BASE_ID + 3, [
                call.args[0].arbitration_id for call in node.bus.send.call_args_list])

            result = node.set_parameters([Parameter(
                'test_health_fault', Parameter.Type.STRING, 'none')])[0]
            self.assertTrue(result.successful, result.reason)
            position_before_clear = node.positions[3]
            node.timer_callback()
            self.assertTrue(node.enabled[3])
            self.assertGreater(node.positions[3], position_before_clear)
        finally:
            node.destroy_node()

    def test_mock_fault_status_controls_enabled_only_in_test_host_mode(self):
        node = CanHostNode(parameter_overrides=[
            Parameter('transport', Parameter.Type.STRING, 'udp_multicast'),
            Parameter('mock_test_mode', Parameter.Type.BOOL, True),
        ])
        try:
            disabled = DiagnosticStatus(
                name='mock_drives.test_health_fault',
                hardware_id='joint_4',
                message='disabled',
            )
            node.on_mock_test_health_fault(disabled)
            self.assertFalse(node.enabled[4])

            disabled.message = 'none'
            node.on_mock_test_health_fault(disabled)
            self.assertTrue(node.enabled[4])
        finally:
            node.destroy_node()


if __name__ == '__main__':
    unittest.main()
