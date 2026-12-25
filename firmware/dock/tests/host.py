"""No USB device, serial port or network required."""
import contextlib
import io
import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "host"))
import dock
import protocol
import topology


class HostTest(unittest.TestCase):
    def test_probe_discovery(self):
        current = dict(product_string="DangoFBT-Dock", serial_number="A", path=b"current")
        legacy = dict(manufacturer_string="Prototype", product_string="Prototype Dock",
                      serial_number="0123456789ABCDEF", path=b"legacy", release_number=0x0100,
                      interface_number=0, usage_page=0xff00, usage=1)
        hid = Mock()
        hid.enumerate.return_value = [current, legacy, dict(legacy, serial_number="unknown"),
                                      dict(legacy, product_string="Other Dock"),
                                      dict(legacy, interface_number=1), dict(legacy, usage_page=1)]
        with patch.dict(sys.modules, hid=hid):
            self.assertEqual(protocol.devices(), [current, legacy])
            hid.enumerate.assert_called_once_with(protocol.VID, protocol.PID)
            with self.assertRaisesRegex(RuntimeError, "found 2"):
                protocol.Dock()
            with patch.object(protocol.Dock, "request", return_value=bytes((1, 0, 1, 3, 8, 3, 15))) as info:
                protocol.Dock("A")
                info.assert_not_called()
                protocol.Dock(legacy["serial_number"])
                info.assert_called_once_with(1)
                info.return_value = bytes(7)
                with self.assertRaisesRegex(RuntimeError, "unrecognized"):
                    protocol.Dock(legacy["serial_number"])
                hid.device.return_value.close.assert_called_once()

    def test_usb_presence_without_sbu(self):
        probe = Mock(serial="dock")
        probe.status.return_value = dict(swd=0, sbu1=0, sbu2=0, default=0)
        probe.orientation.return_value = [(None, 65535, 65535)] * 8
        nodes = [(1, 2, "USB peripheral", "ABC", 3)] + [None] * 8
        with patch.object(dock, "topology", return_value=nodes), contextlib.redirect_stdout(io.StringIO()) as out:
            dock.show_slots(probe, with_usb=True)
            dock.show_slots(probe)
        rows = out.getvalue().splitlines()
        self.assertIn("USB present", rows[1])
        self.assertIn("USB peripheral ABC", rows[1])
        self.assertIn("empty", rows[2])
        self.assertIn("no SBU high", rows[10])
        probe.run.assert_not_called()

    def test_wave_profiles(self):
        bl = protocol.load_profile("bl702")
        self.assertEqual(protocol.compile_action(bl, "isp"),
                         struct.pack("<BHBHBH", 1, 10, 3, 10, 2, 50))
        self.assertEqual(protocol.compile_action(bl, "detect"), struct.pack("<HHH", 10, 100, 250))
        with self.assertRaises(ValueError):
            protocol.compile_action(protocol.load_profile("swd"), "isp")
        with self.assertRaises(ValueError):
            protocol.compile_action(dict(bl, reset=[["reset", 251]]), "reset")
        with self.assertRaises(ValueError):
            protocol.compile_action(dict(bl, slow_min_us=100), "detect")

    def test_reports(self):
        class Device:
            def write(self, data):
                self.packet = data

            def read(self, size, timeout):
                self.assertions()
                return self.packet[1:6] + struct.pack("<BH", 0, 1) + bytes([0x81]) + bytes(55)

            def assertions(inner):
                self.assertEqual(inner.packet, bytes([0, 1, 3]) + bytes(62))

        d = protocol.Dock.__new__(protocol.Dock)
        d.device = Device()
        d.seq = 255
        self.assertEqual(d.request(3), b"\x81")
        with self.assertRaises(ValueError):
            d.request(3, data=bytes(57))

    def test_topology(self):
        nodes = {}
        for root in ("A", "B"):
            nodes[root, "3"] = (protocol.VID, protocol.PID, "DangoFBT-Dock", root, 98)
            for i, path in enumerate(topology.PATHS):
                nodes[root, *path.split(".")] = (0xffff, 0xffff, "ROM", "duplicate", root + str(i))
        with patch.object(sys, "platform", "darwin"), patch.object(topology, "mac_devices", return_value=nodes):
            self.assertEqual([node[4] for node in topology.topology("B")], [f"B{i}" for i in range(9)])
            with self.assertRaises(RuntimeError):
                topology.topology("C")

    def test_roundtrip_no_implicit_detection(self):
        profile = protocol.load_profile("bl702")
        vid, pid, product = profile["app_usb"]
        self.assertEqual(product, "DangoFBT-Tracker")
        rom = tuple(profile["isp_usb"]) + ("B", 2)
        for name in (product, "DangoFBT Tracker BL702"):
            original = (vid, pid, name, "A", 1)
            after = (vid, pid, name, "A", 3)
            snapshots = [[entry] + [None] * 8 for entry in (original, rom, after)]
            with patch.object(dock, "topology", side_effect=snapshots), contextlib.redirect_stdout(io.StringIO()):
                probe = Mock()
                dock.roundtrip(probe, profile, 1)
                self.assertEqual(probe.run.call_args_list, [call(profile, "isp", 1), call(profile, "app", 1)])
            self.assertFalse(dock.matches_usb((vid, 0, name), profile, "app"))
            self.assertFalse(dock.matches_usb((0, pid, name), profile, "app"))

    def test_roundtrip_rejects_unrelated_device(self):
        profile = protocol.load_profile("bl702")
        vid, pid, _ = profile["app_usb"]
        for node in (None, (vid, pid, "Other product", "A", 1)):
            probe = Mock()
            with patch.object(dock, "topology", return_value=[node] + [None] * 8):
                with self.assertRaisesRegex(RuntimeError, "matching application"):
                    dock.roundtrip(probe, profile, 1)
            probe.run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
