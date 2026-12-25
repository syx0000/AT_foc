"""Run with python -m unittest discover -s tools/motor_host -p test_dap.py."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from intelhex import IntelHex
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

    @patch("pyocd.flash.loader.MemoryLoader")
    def test_program(self, loader):
        session = Mock()
        data = b"x" * 4097
        session.target.read_memory_block8.side_effect = [data[:4096], data[4096:]]
        progress = Mock()
        dap_flash.write_verify(session, [(0x08000000, data)], Mock(), progress)
        self.assertEqual(loader.call_args.kwargs["chip_erase"], "sector")
        self.assertTrue(loader.call_args.kwargs["keep_unwritten"])
        loader.return_value.add_data.assert_called_once_with(0x08000000, data)
        loader.return_value.commit.assert_called_once()
        session.target.read_memory_block8.assert_called_with(0x08001000, 1)
        session.target.reset.assert_called_once()
        progress.assert_called_with(100)

    @patch("pyocd.flash.loader.MemoryLoader")
    def test_failed_verify(self, loader):
        session = Mock()
        session.target.read_memory_block8.return_value = [0]
        with self.assertRaisesRegex(ValueError, "08000000"):
            dap_flash.write_verify(session, [(0x08000000, b"x")], Mock(), Mock())
        session.target.reset.assert_not_called()

    @patch("dap_flash.probes")
    def test_probe_replaced_or_ambiguous(self, probes):
        for ids in ([], ["other"], ["a", "a"]):
            probes.return_value = [Mock(unique_id=uid) for uid in ids]
            with self.assertRaises(RuntimeError):
                dap_flash.flash("a", 1000000, [], Mock(), Mock())


if __name__ == "__main__":
    unittest.main()
