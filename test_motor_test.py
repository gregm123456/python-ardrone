import contextlib
import io
import socket
import struct
import unittest
from unittest import mock

import motor_test


def packet(state=0):
    return struct.pack("<IIII", 0x55667788, state, 1, 0)


class Clock:
    def __init__(self):
        self.now = 0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class MotorTest(unittest.TestCase):
    def run_with_packets(self, packets):
        clock = Clock()
        nav = mock.MagicMock()
        nav.__enter__.return_value = nav
        packets = iter(packets)

        def receive(_nav):
            item = next(packets, packet())
            if isinstance(item, BaseException):
                raise item
            return item

        def select_ready(*_args):
            clock.sleep(0.05)
            return [nav], [], []

        with (mock.patch.object(motor_test.bench_drone, "stream_socket", return_value=nav),
              mock.patch.object(motor_test.bench_drone, "latest_packet", side_effect=receive),
              mock.patch.object(motor_test.select, "select", side_effect=select_ready),
              mock.patch.object(motor_test.time, "monotonic", side_effect=clock.monotonic),
              mock.patch.object(motor_test.time, "sleep", side_effect=clock.sleep),
              mock.patch.object(motor_test.libardrone, "at") as send,
              mock.patch.object(motor_test.libardrone, "at_ref") as ref,
              contextlib.redirect_stdout(io.StringIO()) as stdout,
              contextlib.redirect_stderr(io.StringIO()) as stderr):
            try:
                motor_test.run_test()
            except (Exception, KeyboardInterrupt) as exc:
                error = exc
            else:
                error = None
        self.stderr = stderr.getvalue()
        self.stdout = stdout.getvalue()
        return send, ref, error

    def test_takeoff_then_repeated_landing(self):
        send, ref, error = self.run_with_packets(
            [packet(), packet(1 << 6), packet()])
        self.assertIsNone(error)
        requests = [call.args[1] for call in ref.call_args_list]
        self.assertIn(True, requests)
        self.assertLessEqual(requests.count(True), 11)
        self.assertGreater(requests.count(False), 1)
        self.assertFalse(any(requests[requests.index(False):]))
        self.assertIn("FTRIM", [call.args[0] for call in send.call_args_list])

    def test_fault_before_takeoff_refuses_motor_command(self):
        for flag in (1, 1 << 12, 1 << 15, 1 << 19, 1 << 31):
            with self.subTest(flag=flag):
                _, ref, error = self.run_with_packets(
                    [packet(), packet(1 << 6), packet(flag)])
                self.assertIsInstance(error, RuntimeError)
                ref.assert_not_called()

    def test_fault_reports_available_battery_before_refusing(self):
        demo = struct.pack("<IIfffIfffI", 0, 15, 0, 0, 0, 0, 0, 0, 0, 0)
        faulty = packet(1 << 15) + struct.pack("<HH", 0, len(demo) + 4) + demo
        _, ref, error = self.run_with_packets(
            [packet(), packet(1 << 6), faulty])
        self.assertIsInstance(error, RuntimeError)
        self.assertIn("Battery: 15%", self.stdout)
        ref.assert_not_called()

    def test_fault_during_takeoff_still_requests_landing(self):
        _, ref, error = self.run_with_packets(
            [packet(), packet(1 << 6), packet(), packet(1 << 12)])
        self.assertIsInstance(error, RuntimeError)
        self.assertEqual(ref.call_args_list[0].args[1], True)
        self.assertTrue(all(not call.args[1] for call in ref.call_args_list[1:]))
        self.assertGreater(len(ref.call_args_list), 2)

    def test_bad_packet_is_reported_then_valid_telemetry_is_used(self):
        _, ref, error = self.run_with_packets(
            [b"bad", packet(), packet(1 << 6), packet()])
        self.assertIsNone(error)
        self.assertIn("length=3, first 16 bytes=626164", self.stderr)
        self.assertTrue(ref.call_args_list[0].args[1])

    def test_only_bad_packets_do_not_cause_takeoff(self):
        _, ref, error = self.run_with_packets([b"bad"] * 250)
        self.assertIsInstance(error, TimeoutError)
        self.assertIn("first 16 bytes=626164", self.stderr)
        ref.assert_not_called()

    def test_bad_packets_during_takeoff_do_not_refresh_telemetry(self):
        with mock.patch.object(motor_test, "NAV_TIMEOUT", 0.3):
            _, ref, error = self.run_with_packets(
                [packet(), packet(1 << 6), packet()] + [b"bad"] * 50)
        self.assertIsInstance(error, TimeoutError)
        self.assertIn("invalid navdata", self.stderr)
        self.assertTrue(ref.call_args_list[0].args[1])
        self.assertFalse(ref.call_args_list[-1].args[1])

    def test_interrupt_during_takeoff_requests_landing(self):
        _, ref, error = self.run_with_packets(
            [packet(), packet(1 << 6), packet(), KeyboardInterrupt()])
        self.assertIsInstance(error, KeyboardInterrupt)
        self.assertTrue(ref.call_args_list[0].args[1])
        self.assertTrue(all(not call.args[1] for call in ref.call_args_list[1:]))
        self.assertGreater(len(ref.call_args_list), 2)

    def test_refs_encode_takeoff_and_land_with_increasing_sequence(self):
        sock = mock.MagicMock()
        with mock.patch.object(socket, "socket", return_value=sock):
            commands = motor_test.Commands()
            commands.ref(True)
            commands.ref(False)
        base = 0b10001010101000000000000000000
        self.assertEqual(sock.sendto.call_args_list, [
            mock.call(("AT*REF=1,%d\r" % (base + 512)).encode("ascii"),
                      ("192.168.1.1", 5556)),
            mock.call(("AT*REF=2,%d\r" % base).encode("ascii"),
                      ("192.168.1.1", 5556)),
        ])

    def test_without_confirmation_does_not_run(self):
        with (mock.patch("builtins.input", return_value="no"),
              mock.patch.object(motor_test, "run_test") as run,
              contextlib.redirect_stdout(io.StringIO())):
            self.assertEqual(motor_test.main(), 1)
        run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
