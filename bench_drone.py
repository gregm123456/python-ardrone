#!/usr/bin/env python3
"""View AR.Drone 1.0 telemetry and video without flight controls."""

import argparse
import select
import socket
import struct
import sys
import time
from contextlib import ExitStack

import arvideo
import libardrone


DRONE_IP = "192.168.1.1"
TRIGGER = b"\x01\x00\x00\x00"
NAVDATA_MAGIC = 0x55667788


def scale_frame(width, height, image, available_width, available_height):
    if available_width * height <= available_height * width:
        scaled_width = max(1, available_width)
        scaled_height = max(1, height * scaled_width // width)
    else:
        scaled_height = max(1, available_height)
        scaled_width = max(1, width * scaled_height // height)

    if (scaled_width, scaled_height) == (width, height):
        return width, height, image

    runs = []
    for x in range(width):
        start = (x * scaled_width + width - 1) // width
        end = ((x + 1) * scaled_width + width - 1) // width
        if end > start:
            runs.append((x * 3, end - start))

    rows = []
    last_source_y = -1
    for y in range(scaled_height):
        source_y = y * height // scaled_height
        if source_y != last_source_y:
            offset = source_y * width * 3
            row = b"".join(image[offset + x:offset + x + 3] * count
                           for x, count in runs)
            last_source_y = source_y
        rows.append(row)
    return scaled_width, scaled_height, b"".join(rows)


class VideoDisplay:
    def __init__(self, tk, label):
        self.tk = tk
        self.label = label
        self.width = 320
        self.height = 240
        self.frame = None
        label.bind("<Configure>", self.resize)

    def resize(self, event):
        self.width, self.height = event.width, event.height
        if self.frame is not None:
            self.redraw()

    def show_frame(self, width, height, image):
        self.frame = (width, height, image)
        self.redraw()

    def redraw(self):
        width, height, image = scale_frame(*self.frame, self.width, self.height)
        ppm = b"P6\n%d %d\n255\n" % (width, height) + image
        photo = self.tk.PhotoImage(data=ppm, format="PPM")
        self.label.configure(image=photo, text="")
        self.label.image = photo


class Configuration:
    def __init__(self, send, camera, now):
        self.send = send
        self.settings = [("general:navdata_demo", "TRUE")]
        if camera is not None:
            self.settings.append(("video:video_channel", "0" if camera == "front" else "1"))
        self.index = 0
        self.phase = "reset"
        self.deadline = now + 10
        self.next_send = now

    def tick(self, now):
        if self.phase == "done":
            return
        if now >= self.deadline:
            setting = self.settings[self.index][0]
            raise TimeoutError("Configuration handshake timed out for %s (%s)" % (setting, self.phase))
        if now >= self.next_send:
            if self.phase == "ack":
                self.send("CONFIG", *self.settings[self.index])
            else:
                self.send("CTRL", 5, 0)
            self.next_send = now + 0.5

    def navdata(self, ack, now):
        if self.phase == "reset" and not ack:
            self.phase = "ack"
        elif self.phase == "ack" and ack:
            self.phase = "clear"
        elif self.phase == "clear" and not ack:
            self.index += 1
            self.phase = "done" if self.index == len(self.settings) else "ack"
        else:
            return
        self.deadline = now + 10
        self.next_send = now
        self.tick(now)


def stream_socket(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("", port))
        sock.setblocking(False)
        sock.sendto(TRIGGER, (DRONE_IP, port))
        return sock
    except OSError:
        sock.close()
        raise


def latest_packet(sock):
    latest = None
    while True:
        try:
            packet, address = sock.recvfrom(65535)
        except BlockingIOError:
            return latest
        if address[0] == DRONE_IP:
            latest = packet


def read_navdata(packet):
    if len(packet) < 16 or struct.unpack_from("<I", packet)[0] != NAVDATA_MAGIC:
        raise ValueError("invalid navdata header")
    return libardrone.decode_navdata(packet)


def format_navdata(data):
    state = data["drone_state"]
    demo = data.get(0)
    if not isinstance(demo, dict):
        return "Waiting for demo telemetry (bootstrap=%s)" % state["navdata_bootstrap"]
    return (
        "Battery: {battery}% | altitude: {altitude} mm | "
        "pitch/roll/yaw: {theta}/{phi}/{psi} deg | "
        "velocity: {vx:.0f}/{vy:.0f}/{vz:.0f} mm/s | "
        "motor fault: {motor} | emergency: {emergency}"
    ).format(motor=state["motors_mask"], emergency=state["emergency_mask"], **demo)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-video", action="store_true", help="show telemetry only")
    parser.add_argument("--camera", choices=("front", "bottom"), default="front")
    args = parser.parse_args()

    root = None
    display = None
    if not args.no_video:
        try:
            import tkinter as tk
        except ImportError as exc:
            print("Tk is unavailable: %s. Try --no-video." % exc, file=sys.stderr)
            return 1
        try:
            root = tk.Tk()
            root.title("AR.Drone 1.0 - " + args.camera + " camera")
            root.geometry("320x240")
            root.pack_propagate(False)
            label = tk.Label(root, text="Waiting for video...", borderwidth=0,
                             highlightthickness=0, padx=0, pady=0)
            label.pack(fill="both", expand=True)
            display = VideoDisplay(tk, label)
        except tk.TclError as exc:
            print("Cannot open video window: %s. Try --no-video." % exc, file=sys.stderr)
            return 1

    running = True

    def close_window():
        nonlocal running
        running = False

    if root is not None:
        root.protocol("WM_DELETE_WINDOW", close_window)

    try:
        with ExitStack() as stack:
            nav = stack.enter_context(stream_socket(libardrone.ARDRONE_NAVDATA_PORT))
            video = None
            sockets = [nav]
            if root is not None:
                video = stack.enter_context(stream_socket(libardrone.ARDRONE_VIDEO_PORT))
                sockets.append(video)

            seq = 1

            def send(command, *params):
                nonlocal seq
                libardrone.at(command, seq, list(params))
                seq += 1

            print("Listening for drone telemetry; Ctrl-C or close the window to stop.")
            started = time.monotonic()
            configuration = Configuration(send, args.camera if video is not None else None, started)
            next_watchdog = started
            next_report = started
            last_nav = None
            last_video = None
            navdata = None
            warned_video = False
            while running:
                now = time.monotonic()
                if now >= next_watchdog:
                    send("COMWDG")
                    next_watchdog = now + 0.2
                if now - started >= 10 and last_nav is None:
                    raise TimeoutError("No navdata received. Join ardrone_227807 Wi-Fi and check 192.168.1.1.")
                if last_nav is not None and now - last_nav > 10:
                    raise TimeoutError("Drone telemetry stopped for 10 seconds.")
                configuration.tick(now)
                if video is not None and last_video is None and now - started > 10 and not warned_video:
                    print("No video received yet; telemetry can still work.", file=sys.stderr)
                    warned_video = True
                ready, _, _ = select.select(sockets, [], [], 0.05)
                if nav in ready:
                    packet = latest_packet(nav)
                    if packet is not None:
                        try:
                            navdata = read_navdata(packet)
                            last_nav = time.monotonic()
                            configuration.navdata(navdata["drone_state"]["command_mask"], last_nav)
                        except (ValueError, struct.error) as exc:
                            print("Invalid navdata: %s" % exc, file=sys.stderr)
                if video is not None and video in ready:
                    packet = latest_packet(video)
                    if packet is not None:
                        try:
                            width, height, image, _ = arvideo.read_picture(packet)
                            display.show_frame(width, height, image)
                            last_video = time.monotonic()
                        except (AssertionError, IndexError, struct.error, tk.TclError) as exc:
                            print("Could not decode video frame: %s" % exc, file=sys.stderr)
                now = time.monotonic()
                if navdata is not None and now >= next_report:
                    print(format_navdata(navdata), flush=True)
                    next_report = now + 1
                if root is not None and running:
                    root.update()
    except KeyboardInterrupt:
        pass
    except (OSError, TimeoutError) as exc:
        print("Connection failed: %s" % exc, file=sys.stderr)
        return 1
    finally:
        if root is not None:
            root.destroy()
    return 0


if __name__ == "__main__":
    sys.exit(main())
