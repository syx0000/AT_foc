"""Exercise the serial import window without a board or serial driver."""
import os
from types import SimpleNamespace
import unittest
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from PySide6.QtWidgets import QApplication
from serial import SerialException

from motor_host import MotorHost
from parameter_sync import preview as serial_preview, apply as serial_apply


class FakeSerial:
    is_open = True
    port = "COM99"

    def __init__(self):
        self.commands = []

    def write(self, data):
        self.commands.append(data.decode("ascii").strip())
        return len(data)

    def close(self):
        self.is_open = False


def preview(text):
    if text != "hall_delay_us=75":
        raise ValueError("格式错误")
    header = yield "motor params active"
    if header != "OK params active":
        raise ValueError(header)
    delay = yield None
    if delay != "hall_delay_us=50":
        raise ValueError(delay)
    yield None
    return SimpleNamespace(current={"can_node_id": 7, "pole_pairs": 5},
                           changes={"hall_delay_us": (50, 75)}, skipped=("can_node_id",))


def apply(plan):
    ack = yield "motor param set hall_delay_us 75"
    if ack != "OK candidate hall_delay_us=75":
        raise ValueError(ack)
    yield "motor commissioning accept"
    yield "motor commissioning save"
    return "已保存并校验"


class SyncUiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        with patch("motor_host.list_ports.comports", return_value=[]):
            self.host = MotorHost()
        self.host.rx_timer.stop()
        self.host.apply_firmware_profile("rs485", True)
        self.host.serial_port = self.port = FakeSerial()
        self.host.sync_button.click()
        self.dialog = self.host.sync_dialog
        self.dialog.source.setPlainText("hall_delay_us=75")
        for name, callback in [("preview", preview), ("apply", apply)]:
            p = patch("parameter_sync_view.sync." + name, callback)
            p.start()
            self.addCleanup(p.stop)

    def tearDown(self):
        self.dialog.reject()
        self.host.close()

    def preview_changes(self):
        d = self.dialog
        self.assertTrue(d.isModal())
        self.assertFalse(d.apply_button.isEnabled())
        self.assertEqual(self.port.commands, [])
        d.preview_button.click()
        self.host.process_replies("OK params act")
        self.assertTrue(d.busy)
        self.host.process_replies("ive\r\nhall_delay_us=50\r\nhall_angle=0/1/2/3/4/5\r\n")
        self.assertEqual(self.host.active_values["hall_delay_us"], "50")
        self.assertEqual(self.port.commands, ["motor params active"])
        self.assertTrue(d.apply_button.isEnabled())
        self.assertEqual([d.table.item(0, i).text() for i in range(3)], ["hall_delay_us", "50", "75"])

    def test_preview_is_read_only_and_edits_invalidate(self):
        self.preview_changes()
        self.dialog.source.insertPlainText("0")
        self.assertFalse(self.dialog.apply_button.isEnabled())
        self.assertEqual(self.dialog.table.rowCount(), 0)
        self.dialog.preview_button.click()
        self.assertIn("格式错误", self.dialog.message.text())
        self.assertEqual(self.port.commands, ["motor params active"])

    def test_confirm_runs_one_command_per_reply(self):
        self.preview_changes()
        self.dialog.apply_button.click()
        self.assertTrue(self.dialog.source.isReadOnly())
        self.assertFalse(self.dialog.apply_button.isEnabled())
        self.assertEqual(self.port.commands[-1], "motor param set hall_delay_us 75")
        self.host.process_replies("OK candidate hall_delay_us=75\r\n")
        self.assertEqual(self.port.commands[-1], "motor commissioning accept")
        self.host.process_replies("OK candidate applied to runtime parameter manager\r\n")
        self.assertEqual(self.port.commands[-1], "motor commissioning save")
        self.host.process_replies("OK active parameters saved to flash\r\n")
        self.assertFalse(self.dialog.busy)
        self.assertFalse(self.dialog.timeout.isActive())
        self.assertIn("已保存并校验", self.dialog.message.text())

    def test_stop_aborts_and_suppresses_other_commands(self):
        self.preview_changes()
        self.dialog.apply_button.click()
        self.assertFalse(self.host.send_command("speed start 100"))
        self.host.request_active_parameters()
        self.dialog.stop_button.click()
        self.host.process_replies("OK candidate hall_delay_us=75\r\n")
        self.assertFalse(self.dialog.busy)
        self.assertEqual(self.port.commands, ["motor params active", "motor param set hall_delay_us 75",
                                               "motor stop"])

    def test_timeout_late_reply_and_disconnect(self):
        self.preview_changes()
        self.dialog.apply_button.click()
        self.dialog.timeout.timeout.emit()
        self.host.process_replies("OK candidate hall_delay_us=75\r\n")
        self.assertFalse(self.dialog.busy)
        self.assertIn("超时", self.dialog.message.text())
        self.assertEqual(len(self.port.commands), 2)
        self.dialog.preview_button.click()
        self.host.disconnect()
        self.assertFalse(self.dialog.busy)
        self.assertFalse(self.dialog.apply_button.isEnabled())
        self.assertFalse(self.host.sync_button.isEnabled())

    def test_debug_and_commissioning_block_preview(self):
        self.host.debug_enabled = True
        self.dialog.preview_button.click()
        self.host.debug_enabled = False
        self.host.commissioning_command = "identify inertia"
        self.dialog.preview_button.click()
        self.assertEqual(self.port.commands, [])

    def test_write_error_aborts(self):
        self.preview_changes()
        with patch.object(self.port, "write", side_effect=SerialException("offline")):
            self.dialog.apply_button.click()
        self.assertFalse(self.dialog.busy)
        self.assertFalse(self.dialog.apply_button.isEnabled())
        self.assertIn("未完成", self.dialog.message.text())

    @patch("parameter_sync_view.sync.preview", serial_preview)
    @patch("parameter_sync_view.sync.apply", serial_apply)
    def test_real_protocol_end_to_end_with_fragmented_replies(self):
        d = self.dialog
        d.source.setPlainText("> motor params active\nOK params active\npole_pairs=5 "
                              "direction_inverted=1 hall_offset_u16=65509 hall_delay_us=75\ncan_node_id=1\n"
                              "stall_speed_rpm=30 stall_time_ms=1000 encoder_electrical_zero_u16=123")
        status = "OK motor=1 motor_fault=none(0) direction=normal"
        block = ("OK params {}\r\npole_pairs={} direction_inverted=0 hall_offset_u16=322 hall_delay_us={}\r\n"
                 "stall_speed_rpm={} stall_time_ms={}\r\n"
                 "can_node_id=7\r\nhall_next=5/3/1/6/4/2 hall_angle=62430/37577/49680/16592/5004/29856")
        keys = ("pole_pairs", "hall_delay_us", "stall_speed_rpm", "stall_time_ms")
        new_values = (5, 75, 30, 1000)

        def reply(request, response):
            self.assertEqual(self.port.commands[-1], request)
            data = response + "\r\n"
            for start in range(0, len(data), 19):
                self.host.process_replies(data[start:start+19])

        def snapshot():
            reply("status", status)
            reply("motor commissioning diff", "OK diff none")
            reply("motor params active", block.format("active", 4, 50, 20, 800))
            reply("motor params storage", "OK storage source=1 sequence=115 slot_a=1 slot_b=1")

        d.preview_button.click()
        snapshot()
        self.assertEqual(d.table.rowCount(), 4)
        self.assertIn("CAN ID 7", d.message.text())
        self.assertIn("重新标定", d.message.text())
        self.assertIn("堵转兼容", d.message.text())
        d.apply_button.click()
        snapshot()
        commands = []
        for key, value in zip(keys, new_values):
            commands.append(f"motor param set {key} {value}")
            reply(commands[-1], f"OK candidate {key}={value}")
        reply("motor params candidate", block.format("candidate", *new_values))
        reply("status", status)
        reply("motor commissioning accept", "OK candidate applied to runtime parameter manager")
        reply("motor params active", block.format("active", *new_values))
        reply("motor commissioning save", "OK active parameters saved to flash")
        reply("motor params storage", "OK storage source=2 sequence=116 slot_a=1 slot_b=1")
        reply("motor params active", block.format("active", *new_values))
        self.assertEqual([c for c in self.port.commands if c.startswith("motor param set ")], commands)
        for key, value in zip(keys, new_values):
            self.assertEqual(self.host.active_values[key], str(value))
        self.assertFalse(d.busy)
        self.assertIn("116", d.message.text())


if __name__ == "__main__":
    unittest.main()
