import importlib.util
import os
import pathlib
import select
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch

try:
    import serial as pyserial
except ImportError:
    pyserial = None


class SerialException(Exception):
    pass


def load_device_class():
    tango = types.ModuleType("tango")
    tango.AttrWriteType = types.SimpleNamespace(READ_WRITE=1)
    tango.DevState = types.SimpleNamespace()
    server = types.ModuleType("tango.server")
    server.Device = type("Device", (), {})
    server.run = lambda *args, **kwargs: None
    server.attribute = lambda **kwargs: None
    server.device_property = lambda **kwargs: None
    server.command = lambda **kwargs: lambda func: func
    serial = types.ModuleType("serial")
    serial.PARITY_NONE = "N"
    serial.SerialException = SerialException
    path = pathlib.Path(__file__).resolve().parents[1] / "tangods_pic863mercury" / "PIC863Mercury.py"
    spec = importlib.util.spec_from_file_location("pic863_test", str(path))
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {"tango": tango, "tango.server": server, "serial": serial}):
        spec.loader.exec_module(module)
    return module.PIC863Mercury


class FakeSerial:
    def __init__(self, replies):
        self.replies = list(replies)
        self.writes = []
        self.is_open = True

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def read_until(self, expected, size):
        return self.replies.pop(0)

    def close(self):
        self.is_open = False

    def open(self):
        self.is_open = True

    def reset_input_buffer(self):
        self.replies.clear()


class SerialCommunicationTests(unittest.TestCase):
    def setUp(self):
        cls = load_device_class()
        self.device = cls()
        self.device.CtrlID = 2
        self.device.Axis = 1
        self.device._serial_lock = threading.RLock()
        self.device._serial_synchronized = True
        self.device.debug_stream = lambda message: None
        self.device.error_stream = lambda message: None
        self.device.info_stream = lambda message: None
        self.device.Port = "/dev/test"

    def test_query_waits_for_complete_reply_then_checks_error(self):
        self.device.serial = FakeSerial([b"0 2 1=1.25\n", b"0 2 0\n"])
        self.assertEqual(self.device.write_read("POS? 1"), "1.25\n")
        self.assertEqual(self.device.serial.writes, [b"2 POS? 1\n", b"2 ERR?\n"])

    def test_write_only_command_reads_only_error_reply(self):
        self.device.serial = FakeSerial([b"0 2 0\n"])
        self.assertEqual(self.device.write_read("MOV 1 1.25"), "")
        self.assertEqual(self.device.serial.writes, [b"2 MOV 1 1.25\n", b"2 ERR?\n"])

    def test_multiline_response_is_drained_before_error_query(self):
        self.device.serial = FakeSerial([b"0 2 1=1.25 \n", b"2=2.5\n", b"0 2 0\n"])
        self.assertEqual(self.device.write_read("POS?"), "1=1.25 \n2=2.5\n")
        self.assertEqual(self.device.serial.writes, [b"2 POS?\n", b"2 ERR?\n"])

    def test_control_commands_have_no_terminator(self):
        self.device.serial = FakeSerial([b"0 2 0x9005\n", b"0 2 10\n", b"0 2 10\n"])
        self.assertEqual(self.device.write_read(chr(4)), "0x9005\n")
        self.assertEqual(self.device.write_read(chr(24)), "")
        self.assertEqual(self.device.serial.writes,
                         [b"2 \x04", b"2 ERR?\n", b"2 \x18", b"2 ERR?\n"])

    def test_controller_ready_query_uses_single_byte_response(self):
        self.device.serial = FakeSerial([b"0 2 \xb1\n", b"0 2 0\n"])
        self.assertEqual(self.device.write_read(chr(7)), "\xb1\n")
        self.assertEqual(self.device.serial.writes, [b"2 \x07", b"2 ERR?\n"])

    def test_stop_command_accepts_expected_error_code(self):
        self.device.serial = FakeSerial([b"0 2 10\n"])
        self.assertEqual(self.device.write_read("STP"), "")

    def test_error_query_does_not_clear_error_twice(self):
        self.device.serial = FakeSerial([b"0 2 5\n"])
        self.assertEqual(self.device.write_read("ERR?"), "5\n")
        self.assertEqual(self.device.serial.writes, [b"2 ERR?\n"])

    def test_controller_error_is_reported(self):
        self.device.serial = FakeSerial([b"0 2 5\n", b"0 2 0\n"])
        with self.assertRaisesRegex(RuntimeError, "error code 5"):
            self.device.write_read("MOV 1 2")
        self.device.write_read("MOV 1 3")

    def test_timeout_prevents_later_commands_from_using_stale_bytes(self):
        self.device.serial = FakeSerial([b"0 2 1=1.", b"25\n"])
        with self.assertRaises(TimeoutError):
            self.device.write_read("POS? 1")
        with self.assertRaisesRegex(RuntimeError, "not synchronized"):
            self.device.write_read("VEL? 1")
        self.assertEqual(self.device.serial.writes, [b"2 POS? 1\n"])
        self.assertTrue(self.device.is_close_allowed())
        self.device.close()
        self.assertTrue(self.device.is_open_allowed())
        self.device.open()
        self.device.serial.replies.append(b"0 2 0\n")
        self.assertEqual(self.device.write_read("MOV 1 2"), "")

    def test_transactions_do_not_interleave(self):
        entered = threading.Event()
        release = threading.Event()

        class BlockingSerial(FakeSerial):
            def read_until(self, expected, size):
                if not entered.is_set():
                    entered.set()
                    if not release.wait(2):
                        raise TimeoutError("test timed out waiting for release")
                return super().read_until(expected, size)

        self.device.serial = BlockingSerial([b"0 2 1=1\n", b"0 2 0\n", b"0 2 0\n"])
        failures = []

        def send(cmd):
            try:
                self.device.write_read(cmd)
            except Exception as exc:
                failures.append(exc)

        first = threading.Thread(target=send, args=("POS? 1",))
        second = threading.Thread(target=send, args=("MOV 1 2",))
        first.start()
        self.assertTrue(entered.wait(2))
        second.start()
        release.set()
        first.join(2)
        second.join(2)
        self.assertFalse(first.is_alive() or second.is_alive())
        self.assertEqual(failures, [])
        self.assertEqual(self.device.serial.writes,
                         [b"2 POS? 1\n", b"2 ERR?\n", b"2 MOV 1 2\n", b"2 ERR?\n"])

    def test_bad_error_reply_and_partial_write_fail_closed(self):
        self.device.serial = FakeSerial([b"0 2 invalid\n"])
        with self.assertRaisesRegex(ValueError, "Invalid ERR"):
            self.device.write_read("MOV 1 2")
        self.assertFalse(self.device._serial_synchronized)

        self.device._serial_synchronized = True
        self.device.serial.write = lambda data: len(data) - 1
        with self.assertRaises(SerialException):
            self.device.write_read("MOV 1 2")
        self.assertFalse(self.device._serial_synchronized)

    @unittest.skipUnless(pyserial is not None and os.name == "posix", "requires pyserial and a PTY")
    def test_fragmented_reply_over_serial_port(self):
        master, slave = os.openpty()
        port = pyserial.Serial(os.ttyname(slave), 115200, timeout=1)
        self.device.serial = port
        received = []

        def controller():
            pending = b""
            for response in ((b"0 2 1=1.", b"25\n"), (b"0 2 0\n",)):
                while b"\n" not in pending:
                    ready, _, _ = select.select([master], [], [], 2)
                    if not ready:
                        return
                    pending += os.read(master, 1024)
                command, pending = pending.split(b"\n", 1)
                received.append(command)
                for fragment in response:
                    os.write(master, fragment)
                    time.sleep(0.05)

        worker = threading.Thread(target=controller)
        worker.start()
        try:
            self.assertEqual(self.device.write_read("POS? 1"), "1.25\n")
            worker.join(2)
            self.assertFalse(worker.is_alive())
            self.assertEqual(received, [b"2 POS? 1", b"2 ERR?"])
        finally:
            worker.join(2)
            port.close()
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
