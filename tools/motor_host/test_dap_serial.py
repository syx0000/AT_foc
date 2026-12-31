"""Offline checks for sharing a DAP probe with the motor CLI."""
import os
import unittest
from unittest.mock import Mock, call, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication
from serial import SerialException

from motor_host import MotorHost


class DapSerialTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        with patch("motor_host.list_ports.comports", return_value=[]):
            self.host = MotorHost()
        self.addCleanup(self.host.close)
        self.host.rx_timer.stop()
        self.port = Mock(port="COM4", is_open=True, in_waiting=0)
        self.host.serial_port = self.port
        self.host.apply_firmware_profile("rs485", True)

    def receive(self, data):
        self.port.in_waiting = len(data)
        self.port.read.return_value = data
        self.host.read_serial()

    def test_pause_holds_port_and_cancels_all_pending_io(self):
        host = self.host
        host.active_values["pole_pairs"] = "4"
        host.reply_pending = "OK fw=old"
        host.request_active_parameters()
        host.trace_view.start()
        self.assertTrue(host.silent_active)
        self.assertTrue(host.trace_view.command_pending)
        self.port.reset_mock()
        host.begin_dap_programming()
        self.assertFalse(host.connect_button.isEnabled())
        self.assertFalse(host.silent_timer.isActive())
        self.assertFalse(host.trace_view.command_pending)
        self.assertFalse(host.trace_view.command_queue)
        self.assertFalse(host.active_values)
        self.assertEqual(host.reply_pending, "")
        self.assertFalse(host.send_command("version"))
        self.assertFalse(host.send_command("reset"))
        host.toggle_connection()
        host.request_active_parameters()
        host.poll_inertia_status()
        self.receive(b"OK fw=old sensor=hall\r\n")
        self.port.read.assert_not_called()
        self.port.write.assert_not_called()
        self.port.close.assert_not_called()
        self.assertIs(host.serial_port, self.port)
        host.end_dap_programming(True)
        self.assertTrue(host.connect_button.isEnabled())
        self.port.reset_input_buffer.assert_called_once()
        self.assertTrue(host.dap_version_timer.isActive())
        host.dap_version_timer.timeout.emit()
        self.receive(b"OK fw=2026.12.27.3 hw=at_foc_hall_v2.0 sen")
        self.receive(b"sor=rs485\r\n")
        self.assertFalse(host.dap_version_timer.isActive())
        self.assertEqual(host.firmware_type, "rs485")
        self.assertEqual(self.port.write.call_args_list,
                         [call(b"version\r\n"), call(b"motor params active\r\n")])
        self.receive(b"OK params active\r\npole_pairs=5\r\nhall_angle=1/2/3/4/5/6\r\n")
        self.assertEqual(host.active_values["pole_pairs"], "5")
        self.port.close.assert_not_called()

    def test_failure_restores_uart_without_sending_a_reset(self):
        self.host.begin_dap_programming()
        self.host.end_dap_programming(False)
        self.assertFalse(self.host.dap_version_timer.isActive())
        self.assertTrue(self.host.connect_button.isEnabled())
        self.assertTrue(self.host.send_command("version"))
        self.port.write.assert_called_once_with(b"version\r\n")
        self.port.close.assert_not_called()

    def test_port_lost_does_not_switch_devices(self):
        self.host.begin_dap_programming()
        self.port.reset_input_buffer.side_effect = SerialException("removed")
        self.host.end_dap_programming(True)
        self.assertIsNone(self.host.serial_port)
        self.assertTrue(self.host.connect_button.isEnabled())
        self.assertFalse(self.host.dap_version_timer.isActive())
        self.port.write.assert_not_called()

    def test_delayed_version_query_is_bounded_and_cancelled_on_disconnect(self):
        self.host.begin_dap_programming()
        self.host.end_dap_programming(True)
        for _ in range(4):
            self.host.dap_version_timer.stop()
            self.host.dap_version_timer.timeout.emit()
        self.assertEqual(self.port.write.call_args_list, [call(b"version\r\n")] * 3)
        self.assertFalse(self.host.dap_version_timer.isActive())
        self.host.begin_dap_programming()
        self.host.end_dap_programming(True)
        self.host.disconnect()
        self.assertFalse(self.host.dap_version_timer.isActive())

    def test_unconnected_flash_does_not_open_a_serial_port(self):
        self.host.disconnect()
        with patch("motor_host.serial.Serial") as open_port:
            self.host.begin_dap_programming()
            self.host.end_dap_programming(True)
            self.assertFalse(self.host.dap_version_timer.isActive())
            open_port.assert_not_called()


if __name__ == "__main__":
    unittest.main()
