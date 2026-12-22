"""Minimal tests for Arduino bridge module."""
from types import SimpleNamespace
import unittest


class TestArduinoBridge(unittest.TestCase):
    """Test cases for ArduinoBridge."""

    def test_import(self):
        """Test that the module can be imported."""
        try:
            from waybionic_hardware import arduino_bridge  # noqa: F401
            self.assertTrue(True)
        except ImportError:
            self.fail('Failed to import arduino_bridge')

    def test_joint_names_match_old_arm_model(self):
        """Joint states target the imported old-arm URDF joints."""
        from waybionic_hardware.arduino_bridge import JOINT_NAMES

        self.assertEqual(JOINT_NAMES, [
            'old_arm_base_yaw_joint',
            'old_arm_shoulder_pitch_joint',
            'old_arm_elbow_pitch_joint',
            'old_arm_wrist_roll_joint',
        ])

    def make_bridge(self):
        from waybionic_hardware.arduino_bridge import ArduinoBridge

        bridge = ArduinoBridge.__new__(ArduinoBridge)
        bridge.serial_port = SimpleNamespace(writes=[])
        bridge.serial_port.write = lambda data: bridge.serial_port.writes.append(data)
        bridge.serial_lock = __import__('threading').Lock()
        bridge.state_lock = __import__('threading').RLock()
        bridge.dry_run = False
        bridge.connected = True
        bridge.ready = True
        bridge.faulted = False
        bridge.motion_active = True
        bridge.motion_duration = 0.0
        bridge.move_acknowledged = True
        bridge.holds_pending = 0
        bridge.hold_sent_monotonic = 0.0
        bridge.segment_duration = 0.3
        bridge.current = [90.0, 35.0, 151.5, 27.5]
        bridge.sequence_active = True
        bridge.command_kind = 'RUN'
        bridge.stop_requested = False
        bridge.home_completed = True
        bridge.awaiting_probe = False
        bridge.probe_sent_monotonic = None
        bridge.last_error = ''
        bridge.last_status = 'moving'
        bridge.get_logger = lambda: SimpleNamespace(
            debug=lambda message: None, warning=lambda message: None)
        return bridge

    def test_error_latches_fault_and_stops_motion(self):
        bridge = self.make_bridge()

        bridge.process_serial_line('ERROR,OVER_CURRENT')

        self.assertFalse(bridge.connected)
        self.assertFalse(bridge.ready)
        self.assertTrue(bridge.faulted)
        self.assertFalse(bridge.motion_active)
        self.assertFalse(bridge.sequence_active)
        self.assertEqual(bridge.serial_port.writes, [b'HOLD\n'])

    def test_malformed_response_latches_fault_and_stops_motion(self):
        bridge = self.make_bridge()

        bridge.process_serial_line('garbled response')

        self.assertEqual(bridge.last_status, 'malformed-response')
        self.assertTrue(bridge.faulted)
        self.assertFalse(bridge.motion_active)
        self.assertEqual(bridge.serial_port.writes, [b'HOLD\n'])

    def test_read_failure_freezes_motion_and_requests_hold(self):
        bridge = self.make_bridge()

        bridge._latch_fault('serial-read-failed', 'read failed')

        self.assertFalse(bridge.connected)
        self.assertFalse(bridge.motion_active)
        self.assertFalse(bridge.sequence_active)
        self.assertEqual(bridge.serial_port.writes, [b'HOLD\n'])

    def test_response_watchdog_latches_fault(self):
        from waybionic_hardware.arduino_bridge import RESPONSE_TIMEOUT_SECONDS

        bridge = self.make_bridge()
        bridge.last_response_monotonic = __import__('time').monotonic() - (
            RESPONSE_TIMEOUT_SECONDS + 1.0)
        bridge.current = [0.0, 0.0, 0.0, 0.0]
        bridge.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: None))
        bridge.joint_publisher = SimpleNamespace(publish=lambda message: None)

        bridge.publish_estimated_state()

        self.assertTrue(bridge.faulted)
        self.assertEqual(bridge.last_status, 'serial-read-failed')
        self.assertEqual(bridge.serial_port.writes, [b'HOLD\n'])

    def test_arrived_after_stop_does_not_start_next_move(self):
        from std_msgs.msg import String

        bridge = self.make_bridge()
        bridge.send_move = lambda target, command_kind: bridge.serial_port.writes.append(
            f'{command_kind}:{target}')
        bridge.handle_command(String(data='STOP'))
        bridge.process_serial_line('OK,ARRIVED')

        self.assertTrue(bridge.stop_requested)
        self.assertFalse(bridge.sequence_active)
        self.assertEqual(len(bridge.serial_port.writes), 1)
        self.assertEqual(bridge.serial_port.writes[0], b'HOLD\n')

    def test_a_move_after_stop_waits_for_the_hold_to_be_confirmed(self):
        from std_msgs.msg import String

        bridge = self.make_bridge()
        for command in ('STOP', 'HOME', 'RUN'):
            bridge.handle_command(String(data=command))

        # A HOME sent now would move the arm while the late OK,HOLD reports it stopped.
        self.assertEqual(bridge.serial_port.writes, [b'HOLD\n'])
        self.assertEqual(bridge.last_status, 'hold-requested')

        bridge.process_serial_line('OK,HOLD')
        self.assertEqual(bridge.last_status, 'held')
        bridge.handle_command(String(data='HOME'))
        self.assertTrue(bridge.motion_active)
        self.assertTrue(bridge.serial_port.writes[-1].startswith(b'MOVE,'))

    def test_an_unconfirmed_stop_becomes_a_fault(self):
        from std_msgs.msg import String
        from waybionic_hardware.arduino_bridge import HANDSHAKE_TIMEOUT_SECONDS

        bridge = self.make_bridge()
        bridge.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: None))
        bridge.joint_publisher = SimpleNamespace(publish=lambda message: None)
        bridge.last_response_monotonic = __import__('time').monotonic()
        bridge.handle_command(String(data='STOP'))
        # The answer to an earlier ID does not confirm the stop.
        bridge.process_serial_line('READY,IK4,1')
        self.assertEqual(bridge.last_status, 'hold-requested')

        bridge.hold_sent_monotonic -= HANDSHAKE_TIMEOUT_SECONDS + 0.1
        bridge.publish_estimated_state()

        self.assertTrue(bridge.faulted)
        self.assertEqual(bridge.last_status, 'hold-timeout')

    def test_stop_is_sent_again_after_a_fault(self):
        from std_msgs.msg import String

        bridge = self.make_bridge()
        bridge._latch_fault('serial-read-failed', 'read failed')
        bridge.handle_command(String(data='STOP'))

        self.assertEqual(bridge.serial_port.writes, [b'HOLD\n', b'HOLD\n'])
        self.assertTrue(bridge.faulted)
        self.assertEqual(bridge.last_status, 'serial-read-failed')

    def test_an_arrival_from_the_previous_move_does_not_finish_home(self):
        from std_msgs.msg import String

        bridge = self.make_bridge()
        bridge.home_completed = False
        bridge.current = [60.0, 95.0, 125.0, 60.0]
        bridge.handle_command(String(data='HOME'))
        bridge.process_serial_line('OK,ARRIVED')
        self.assertTrue(bridge.motion_active)
        self.assertFalse(bridge.home_completed)

        bridge.process_serial_line('OK,MOVE')
        bridge.process_serial_line('OK,ARRIVED')
        self.assertFalse(bridge.motion_active)
        self.assertTrue(bridge.home_completed)

    def test_a_move_that_crosses_a_hold_switch_press_is_held(self):
        bridge = self.make_bridge()
        bridge.send_move([60.0, 95.0, 125.0, 60.0], 'RUN')
        bridge.process_serial_line('OK,SWITCH HOLD')
        bridge.process_serial_line('OK,MOVE')

        self.assertEqual(bridge.serial_port.writes[-1], b'HOLD\n')
        self.assertEqual(bridge.last_status, 'hold-requested')

    def test_an_arduino_restart_during_a_move_is_a_fault(self):
        bridge = self.make_bridge()
        bridge.process_serial_line('READY,IK4,1')

        self.assertTrue(bridge.faulted)
        self.assertEqual(bridge.last_status, 'arduino-reset')
        self.assertFalse(bridge.motion_active)

    def test_dry_run_stop_completes_hold(self):
        from std_msgs.msg import String

        bridge = self.make_bridge()
        bridge.dry_run = True

        bridge.handle_command(String(data='STOP'))

        self.assertEqual(bridge.last_status, 'held')
        self.assertTrue(bridge.stop_requested)
        self.assertFalse(bridge.motion_active)

    def test_home_and_run_require_ready_home_sequence(self):
        from std_msgs.msg import String

        bridge = self.make_bridge()
        bridge.ready = False
        bridge.handle_command(String(data='HOME'))
        self.assertEqual(bridge.last_status, 'home-rejected-not-ready')

        bridge.ready = True
        bridge.home_completed = False
        bridge.handle_command(String(data='RUN'))
        self.assertEqual(bridge.last_status, 'run-rejected-home-required')

    def test_short_segment_is_raised_to_servo_speed_limit(self):
        from waybionic_hardware.arduino_bridge import minimum_motion_duration

        bridge = self.make_bridge()
        target = [60.0, 95.0, 125.0, 60.0]

        bridge.send_move(target, 'RUN')

        self.assertGreaterEqual(
            bridge.motion_duration, minimum_motion_duration(bridge.current, target))
        self.assertGreater(bridge.motion_duration, 0.3)
        self.assertIn(
            f',{int(bridge.motion_duration * 1000)}\n',
            bridge.serial_port.writes[-1].decode('ascii'))

    def test_fault_is_reported_as_diagnostic_error(self):
        from diagnostic_msgs.msg import DiagnosticStatus

        bridge = self.make_bridge()
        bridge.faulted = True
        bridge.last_status = 'arduino-error'
        bridge.diagnostics_publisher = SimpleNamespace(
            publish=lambda message: setattr(bridge, 'diagnostic', message))
        bridge.status_publisher = SimpleNamespace(
            publish=lambda message: setattr(bridge, 'motion_status', message))
        bridge.count_subscribers = lambda topic: 1
        bridge.port = '/dev/fake'
        bridge.baud = 115200
        bridge.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: None))

        bridge.publish_diagnostics()

        self.assertEqual(bridge.diagnostic.status[0].level, DiagnosticStatus.ERROR)
        self.assertEqual(bridge.diagnostic.status[1].message, 'robot_state_publisher connected')
        self.assertEqual(bridge.diagnostic.status[2].level, DiagnosticStatus.WARN)

    def test_unhandshaken_connection_is_not_reported_healthy(self):
        from diagnostic_msgs.msg import DiagnosticStatus

        bridge = self.make_bridge()
        bridge.ready = False
        bridge.last_status = 'connected'
        bridge.diagnostics_publisher = SimpleNamespace(
            publish=lambda message: setattr(bridge, 'diagnostic', message))
        bridge.status_publisher = SimpleNamespace(
            publish=lambda message: setattr(bridge, 'motion_status', message))
        bridge.count_subscribers = lambda topic: 1
        bridge.port = '/dev/fake'
        bridge.baud = 115200
        bridge.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: None))

        bridge.publish_diagnostics()

        self.assertEqual(bridge.diagnostic.status[0].level, DiagnosticStatus.WARN)
        self.assertEqual(bridge.motion_status.data, 'CONNECTING')

    def test_shutdown_requests_hold_before_closing_port(self):
        import rclpy
        from unittest.mock import patch
        from waybionic_hardware.arduino_bridge import ArduinoBridge

        class FakePort:
            def __init__(self):
                self.writes = []
                self.closed = False

            def write(self, data):
                self.writes.append(data)

            def close(self):
                self.closed = True

        rclpy.init()
        try:
            with patch.object(ArduinoBridge, 'connect_to_arduino'):
                bridge = ArduinoBridge()
            bridge.serial_port = FakePort()
            bridge.connected = True
            bridge.motion_active = True
            bridge.serial_reader = None

            bridge.destroy_node()

            self.assertEqual(bridge.serial_port.writes, [b'HOLD\n'])
            self.assertTrue(bridge.serial_port.closed)
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
