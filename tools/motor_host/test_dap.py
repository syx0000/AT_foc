"""Run with python -m unittest discover -s tools/motor_host -p test_dap.py."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import MagicMock, Mock, call, patch

from intelhex import IntelHex
from pyocd.core.exceptions import TransferError
import dap_flash


class DapTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "测试.hex"

    def test_sparse(self):
        IntelHex({0x08000000: 1, 0x0807FFFF: 2}).write_hex_file(str(self.path))
        self.assertEqual(dap_flash.read_hex(self.path),
                         [(0x08000000, b"\x01"), (0x0807FFFF, b"\x02")])

    def test_outside_flash(self):
        for address in (0x07FFFFFF, 0x08080000, 0x1FFF8000):
            IntelHex({address: 1}).write_hex_file(str(self.path))
            with self.assertRaises(ValueError):
                dap_flash.read_hex(self.path)

    def test_bad_image(self):
        from intelhex import IntelHexError
        for text in ("", ":00000001FF", ":0100000001FE", ":0100000001FF\n:00000001FF",
                     ":00000001FF\n:0100000001FE\n:00000001FF"):
            self.path.write_text(text)
            with self.assertRaises((ValueError, IntelHexError)):
                dap_flash.read_hex(self.path)

    @patch("dap_flash.configure_probe")
    @patch("dap_flash.pack_path", return_value=Path("test.pack"))
    @patch("dap_flash.probes", return_value=[Mock(unique_id="atk")])
    def test_session_limits_in_flight_packets_at_10mhz(self, probes, pack, configure):
        session = dap_flash._open_session("atk", 10_000_000, Mock())
        self.addCleanup(session.close)
        self.assertEqual(session.options["frequency"], 10_000_000)
        self.assertTrue(session.options["cmsis_dap.limit_packets"])
        self.assertFalse(session.options["cmsis_dap.deferred_transfers"])
        self.assertFalse(session.options["auto_unlock"])
        self.assertFalse(session.options["resume_on_disconnect"])
        self.assertEqual(session.options["connect_mode"], "halt")

    @patch("dap_flash._open_session")
    @patch("pyocd.flash.loader.MemoryLoader")
    def test_program(self, loader, connect):
        session = connect.return_value.__enter__.return_value
        data = b"x" * 4097
        session.target.read_memory_block8.side_effect = lambda addr, size: b"x" * size
        progress = Mock()
        dap_flash.flash("a", 10_000_000, [(0x08000000, data)], Mock(), progress)
        self.assertEqual(loader.call_args.kwargs["chip_erase"], "sector")
        self.assertTrue(loader.call_args.kwargs["keep_unwritten"])
        loader.return_value.add_data.assert_called_once_with(0x08000000, data)
        loader.return_value.commit.assert_called_once()
        session.target.flush.assert_called_once()
        session.target.read_memory_block8.assert_called_with(0x08001000, 1)
        session.target.reset.assert_called_once()
        progress.assert_called_with(100)

    @patch("dap_flash._open_session")
    @patch("pyocd.flash.loader.MemoryLoader")
    def test_wrong_response_reconnects_and_restarts_verify_without_rewriting(self, loader, connect):
        first, second = MagicMock(), MagicMock()
        connect.side_effect = [first, second]
        t1 = first.__enter__.return_value.target
        t2 = second.__enter__.return_value.target
        error = "DAP_TRANSFER_BLOCK response error: response is for command 05"
        t1.read_memory_block8.side_effect = [b"x", TransferError(error)]
        t2.read_memory_block8.side_effect = [b"x", b"y" * 128, b"y"]
        status, progress = Mock(), Mock()
        segments = [(0x08000001, b"x"), (0x08000200, b"y" * 129)]
        dap_flash.flash("atk", 10_000_000, segments, status, progress)
        self.assertEqual(connect.call_args_list, [call("atk", 10_000_000, status),
                                                  call("atk", 2_000_000, status)])
        self.assertTrue(any(error in c.args[0] for c in status.call_args_list))
        self.assertEqual(t2.read_memory_block8.call_args_list,
                         [call(0x08000001, 1), call(0x08000200, 128), call(0x08000280, 1)])
        loader.assert_called_once()
        loader.return_value.commit.assert_called_once()
        first.__exit__.assert_called_once()
        t1.reset.assert_not_called()
        t2.reset.assert_called_once()
        progress.assert_called_with(100)

    @patch("dap_flash._open_session")
    @patch("pyocd.flash.loader.MemoryLoader")
    def test_verify_only_no_write(self, loader, connect):
        target = connect.return_value.__enter__.return_value.target
        target.read_memory_block8.return_value = [0xAB]
        progress = Mock()
        dap_flash.flash("a", 10_000_000, [(0x08000000, b"\xab")], Mock(), progress,
                        verify_only=True)
        loader.assert_not_called()
        target.reset.assert_called_once()
        progress.assert_called_with(100)

    @patch("dap_flash._open_session")
    @patch("pyocd.flash.loader.MemoryLoader")
    def test_verify_failure_stops_after_one_retry_and_never_increases_clock(self, loader, connect):
        target = connect.return_value.__enter__.return_value.target
        target.read_memory_block8.side_effect = [[], TransferError("no response")]
        progress, status = Mock(), Mock()
        with self.assertRaisesRegex(RuntimeError, "08000000.*no response"):
            dap_flash.flash("a", 500_000, [(0x08000000, b"x")], status, progress, verify_only=True)
        self.assertEqual(connect.call_args_list, [call("a", 500_000, status)] * 2)
        loader.assert_not_called()
        target.reset.assert_not_called()
        self.assertNotIn(call(100), progress.call_args_list)

    @patch("dap_flash._open_session")
    @patch("pyocd.flash.loader.MemoryLoader")
    def test_mismatch_reports_first_bad_byte_without_retry(self, loader, connect):
        target = connect.return_value.__enter__.return_value.target
        target.read_memory_block8.return_value = [0x78, 0x00]
        with self.assertRaisesRegex(ValueError, "08000001.*0x79.*0x00"):
            dap_flash.flash("a", 10_000_000, [(0x08000000, b"xy")], Mock(), Mock())
        connect.assert_called_once()
        target.reset.assert_not_called()

    @patch("dap_flash._open_session")
    @patch("pyocd.flash.loader.MemoryLoader")
    def test_program_failure_is_not_retried(self, loader, connect):
        loader.return_value.commit.side_effect = TransferError("write failed")
        with self.assertRaisesRegex(TransferError, "write failed"):
            dap_flash.flash("a", 10_000_000, [(0x08000000, b"x")], Mock(), Mock())
        connect.assert_called_once()
        loader.return_value.commit.assert_called_once()
        target = connect.return_value.__enter__.return_value.target
        target.read_memory_block8.assert_not_called()
        target.reset.assert_not_called()

    @patch("dap_flash.probes")
    def test_probe_replaced_or_ambiguous(self, probes):
        for ids in ([], ["other"], ["a", "a"]):
            probes.return_value = [Mock(unique_id=uid) for uid in ids]
            with self.assertRaises(RuntimeError):
                dap_flash.flash("a", 1000000, [(0x08000000, b"x")], Mock(), Mock())

    @patch("dap_flash.probes", return_value=[Mock(description="ATK", unique_id="atk")])
    @patch("dap_flash.flash")
    def test_program_button_with_serial_connected(self, flash, probes):
        import os
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication, QMessageBox, QPushButton, QWidget
        from dap_view import DapJob, DapView

        app = QApplication.instance() or QApplication([])
        host = QWidget()
        host.serial_port = Mock(is_open=True)
        host.commissioning_command = None
        host.sync_dialog = Mock(busy=False)
        host.pending_mode_request = None
        host.mode_started = {"speed": False}
        host.begin_dap_programming = Mock()
        host.end_dap_programming = Mock()
        view = DapView(host)
        host.end_dap_programming.side_effect = lambda success: self.assertFalse(view.busy)
        self.assertEqual(view.speed.currentData(), 10_000_000)
        IntelHex({0x08000000: 1}).write_hex_file(str(self.path))
        view.path.setText(str(self.path))
        buttons = {b.text(): b for b in view.findChildren(QPushButton)}
        self.assertNotIn("仅校验并复位", buttons)
        program = buttons["烧录并校验"]
        with patch.object(DapJob, "start") as start, patch.object(QMessageBox, "warning") as warning, \
                patch.object(QMessageBox, "question", return_value=QMessageBox.No) as confirm:
            buttons["刷新探针"].click()
            view.job.run()
            view.job.finished.emit()
            probes.assert_called_once()
            host.begin_dap_programming.assert_not_called()
            host.end_dap_programming.assert_not_called()
            start.reset_mock()
            host.commissioning_command = "identify inertia"
            program.click()
            host.commissioning_command = None
            host.sync_dialog.busy = True
            program.click()
            host.sync_dialog.busy = False
            host.pending_mode_request = "speed"
            program.click()
            host.pending_mode_request = None
            host.mode_started["speed"] = True
            program.click()
            host.mode_started["speed"] = False
            self.assertEqual(warning.call_count, 4)
            confirm.assert_not_called()
            program.click()
            self.assertIn("电机已停止且功率输出已关闭", confirm.call_args.args[2])
            self.assertEqual(confirm.call_args.args[-1], QMessageBox.No)

            def running_during_confirmation(*args):
                host.mode_started["speed"] = True
                return QMessageBox.Yes

            confirm.side_effect = running_during_confirmation
            program.click()
            self.assertEqual(warning.call_count, 5)
            start.assert_not_called()
            host.begin_dap_programming.assert_not_called()
            host.mode_started["speed"] = False
            confirm.side_effect = None
            confirm.return_value = QMessageBox.Yes
            for success in (True, False):
                flash.side_effect = None if success else RuntimeError("write failed")
                program.click()
                job = view.job
                self.assertFalse(job.succeeded)
                host.begin_dap_programming.assert_called_once()
                self.assertFalse(program.isEnabled())
                view.start()
                view.scan()
                start.assert_called_once()
                job.run()
                flash.assert_called_once()
                self.assertEqual(flash.call_args.args[:3], ("atk", 10_000_000, [(0x08000000, b"\x01")]))
                self.assertFalse(flash.call_args.kwargs)
                self.assertIs(job.succeeded, success)
                job.finished.emit()
                host.end_dap_programming.assert_called_once_with(success)
                self.assertTrue(program.isEnabled())
                host.begin_dap_programming.reset_mock()
                host.end_dap_programming.reset_mock()
                start.reset_mock()
                flash.reset_mock()
        host.serial_port.close.assert_not_called()
        host.close()


if __name__ == "__main__":
    unittest.main()
