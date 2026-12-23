import contextlib
import io
import socket
import struct
import unittest
from unittest import mock

import arvideo
import bench_drone
import libardrone


def demo_packet(command_ack=False):
    demo = struct.pack("<IIfffIfffI", 0, 75, 12000.0, -3000.0, 90000.0,
                       125, 1.0, 2.0, 3.0, 4)
    state = (1 << 12) | (int(command_ack) << 6)
    return (struct.pack("<IIII", 0x55667788, state, 42, 0) +
            struct.pack("<HH", 0, len(demo) + 4) + demo)


def blank_frame():
    bits = ""

    def write(value, width):
        nonlocal bits
        bits += format(value, "0%db" % width)

    def align():
        nonlocal bits
        bits += "0" * (-len(bits) % 8)

    write(32, 22)
    write(2, 2)
    write(2, 3)
    write(0, 3)
    write(0, 5)
    write(1, 32)
    for row in range(15):
        if row:
            align()
            write(32, 22)
            write(0, 5)
        for _ in range(20):
            write(0, 1)
            write(128, 8)
            for _ in range(6):
                write(0, 10)
    align()
    write(63, 22)
    bits += "0" * (-len(bits) % 32)
    return b"".join(struct.pack("<I", int(bits[i:i + 32], 2))
                    for i in range(0, len(bits), 32))


class BenchDroneTest(unittest.TestCase):
    def test_video_scales_to_fit_without_distortion(self):
        image = b"".join(bytes((x, y, 0)) for y in range(2) for x in range(3))
        width, height, scaled = bench_drone.scale_frame(3, 2, image, 8, 8)
        self.assertEqual((width, height), (8, 5))
        self.assertEqual(scaled[:24], b"".join(
            bytes((x, 0, 0)) for x in (0, 0, 0, 1, 1, 1, 2, 2)))
        self.assertEqual(scaled[-24:], b"".join(
            bytes((x, 1, 0)) for x in (0, 0, 0, 1, 1, 1, 2, 2)))
        width, height, scaled = bench_drone.scale_frame(3, 2, image, 2, 2)
        self.assertEqual((width, height, scaled), (2, 1, b"\0\0\0\1\0\0"))

    def test_video_redraws_last_frame_on_resize(self):
        tk = mock.Mock()
        label = mock.Mock()
        display = bench_drone.VideoDisplay(tk, label)
        display.show_frame(2, 1, b"\xff\0\0\0\xff\0")
        display.resize(mock.Mock(width=5, height=5))
        photo = tk.PhotoImage.call_args
        self.assertEqual(photo.kwargs["data"], b"P6\n5 2\n255\n" +
                         (b"\xff\0\0" * 3 + b"\0\xff\0" * 2) * 2)
        label.configure.assert_called_with(image=tk.PhotoImage.return_value, text="")
        self.assertIs(label.image, tk.PhotoImage.return_value)

    def test_video_window_displays_decoded_frames(self):
        nav = mock.MagicMock()
        video = mock.MagicMock()
        nav.__enter__.return_value = nav
        video.__enter__.return_value = video
        tk = mock.MagicMock()
        frame = (2, 1, b"\xff\0\0\0\xff\0", None)
        with (mock.patch("sys.argv", ["bench_drone.py"]),
              mock.patch.dict("sys.modules", {"tkinter": tk}),
              mock.patch.object(bench_drone, "stream_socket", side_effect=[nav, video]),
              mock.patch.object(bench_drone, "latest_packet", return_value=b"frame"),
              mock.patch.object(bench_drone.arvideo, "read_picture", return_value=frame),
              mock.patch.object(bench_drone.select, "select",
                                side_effect=[([video], [], []), KeyboardInterrupt]),
              mock.patch.object(libardrone, "at"),
              contextlib.redirect_stdout(io.StringIO())):
            self.assertEqual(bench_drone.main(), 0)
        tk.Label.return_value.bind.assert_called_once()
        self.assertTrue(tk.PhotoImage.call_args.kwargs["data"].startswith(b"P6\n320 160\n"))
        tk.Label.return_value.configure.assert_called_with(
            image=tk.PhotoImage.return_value, text="")

    def test_navdata_and_invalid_header(self):
        data = bench_drone.read_navdata(demo_packet())
        self.assertEqual(data[0]["battery"], 75)
        self.assertEqual(data[0]["theta"], 12)
        self.assertIn("motor fault: 1", bench_drone.format_navdata(data))
        with self.assertRaises(ValueError):
            bench_drone.read_navdata(b"bad")

    def test_python3_video_decoder_produces_rgb(self):
        width, height, image, _ = arvideo.read_picture(blank_frame())
        self.assertEqual((width, height), (320, 240))
        self.assertEqual(len(image), 320 * 240 * 3)
        self.assertEqual(image[:3], b"\0\x87\0")

    def test_at_commands_are_encoded_for_python3(self):
        fake = mock.MagicMock()
        with mock.patch.object(socket, "socket", return_value=fake):
            libardrone.at_config(1, "general:navdata_demo", "TRUE")
        fake.sendto.assert_called_once_with(
            b'AT*CONFIG=1,"general:navdata_demo","TRUE"\r',
            ("192.168.1.1", 5556))
        fake.close.assert_called_once()

    def test_stream_trigger(self):
        fake = mock.MagicMock()
        with mock.patch.object(socket, "socket", return_value=fake):
            self.assertIs(bench_drone.stream_socket(5554), fake)
        fake.bind.assert_called_once_with(("", 5554))
        fake.sendto.assert_called_once_with(b"\x01\x00\x00\x00", ("192.168.1.1", 5554))

    def test_camera_config_waits_for_each_ack_and_reset(self):
        for camera, channel in (("front", "0"), ("bottom", "1")):
            with self.subTest(camera=camera):
                send = mock.Mock()
                config = bench_drone.Configuration(send, camera, 0)
                config.tick(0)
                config.navdata(1, 0.1)
                self.assertEqual(send.call_args_list, [mock.call("CTRL", 5, 0)])
                for now, ack in enumerate((0, 1, 0, 1, 0), 1):
                    config.navdata(ack, now)
                self.assertEqual(send.call_args_list, [
                    mock.call("CTRL", 5, 0),
                    mock.call("CONFIG", "general:navdata_demo", "TRUE"),
                    mock.call("CTRL", 5, 0),
                    mock.call("CONFIG", "video:video_channel", channel),
                    mock.call("CTRL", 5, 0),
                ])
                self.assertEqual(config.phase, "done")

    def test_config_retries_and_times_out(self):
        send = mock.Mock()
        config = bench_drone.Configuration(send, "bottom", 0)
        config.tick(0)
        config.navdata(0, 0.1)
        config.tick(0.6)
        self.assertEqual(send.call_args_list[-2:], [
            mock.call("CONFIG", "general:navdata_demo", "TRUE"),
            mock.call("CONFIG", "general:navdata_demo", "TRUE"),
        ])
        with self.assertRaisesRegex(TimeoutError, "general:navdata_demo"):
            config.tick(10.1)

    def test_telemetry_only_sends_no_flight_commands(self):
        nav = mock.MagicMock()
        nav.__enter__.return_value = nav
        with (mock.patch("sys.argv", ["bench_drone.py", "--no-video"]),
              mock.patch.object(bench_drone, "stream_socket", return_value=nav),
              mock.patch.object(bench_drone, "latest_packet",
                                side_effect=[demo_packet(), demo_packet(True), demo_packet()]),
              mock.patch.object(bench_drone.select, "select",
                                side_effect=[([nav], [], [])] * 3 + [KeyboardInterrupt]),
              mock.patch.object(libardrone, "at") as send,
              contextlib.redirect_stdout(io.StringIO()) as output):
            self.assertEqual(bench_drone.main(), 0)
        self.assertIn("Battery: 75%", output.getvalue())
        self.assertEqual([call.args[0] for call in send.call_args_list],
                         ["COMWDG", "CTRL", "CONFIG", "CTRL"])

    def test_bottom_camera_startup_sends_channel_after_navdata_config(self):
        nav = mock.MagicMock()
        video = mock.MagicMock()
        nav.__enter__.return_value = nav
        video.__enter__.return_value = video
        packets = [demo_packet(ack) for ack in (False, True, False, True, False)]
        with (mock.patch("sys.argv", ["bench_drone.py", "--camera", "bottom"]),
              mock.patch.dict("sys.modules", {"tkinter": mock.MagicMock()}),
              mock.patch.object(bench_drone, "stream_socket", side_effect=[nav, video]),
              mock.patch.object(bench_drone, "latest_packet", side_effect=packets),
              mock.patch.object(bench_drone.select, "select",
                                side_effect=[([nav], [], [])] * 5 + [KeyboardInterrupt]),
              mock.patch.object(libardrone, "at") as send,
              contextlib.redirect_stdout(io.StringIO())):
            self.assertEqual(bench_drone.main(), 0)
        self.assertEqual([(call.args[0], call.args[2]) for call in send.call_args_list], [
            ("COMWDG", []),
            ("CTRL", [5, 0]),
            ("CONFIG", ["general:navdata_demo", "TRUE"]),
            ("CTRL", [5, 0]),
            ("CONFIG", ["video:video_channel", "1"]),
            ("CTRL", [5, 0]),
        ])


if __name__ == "__main__":
    unittest.main()
