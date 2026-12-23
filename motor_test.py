#!/usr/bin/env python3
"""Request a short AR.Drone 1.0 takeoff, then repeatedly request landing."""

import select
import struct
import sys
import time

import bench_drone
import libardrone


INTERVAL = 0.2
TAKEOFF_SECONDS = 2
LAND_SECONDS = 3
NAV_TIMEOUT = 2


class Commands:
    def __init__(self):
        self.sequence = 1

    def send(self, command, *params):
        libardrone.at(command, self.sequence, list(params))
        self.sequence += 1

    def ref(self, takeoff):
        libardrone.at_ref(self.sequence, takeoff)
        self.sequence += 1


def check_state(data, before_takeoff=False):
    state = data["drone_state"]
    problems = [name for name in ("emergency_mask", "motors_mask", "vbat_low",
                                   "angles_out_of_range") if state[name]]
    if before_takeoff and state["fly_mask"]:
        problems.append("already flying")
    if problems:
        raise RuntimeError("Drone reports: " + ", ".join(problems))


def run_test():
    commands = Commands()
    with bench_drone.stream_socket(libardrone.ARDRONE_NAVDATA_PORT) as nav:
        start = time.monotonic()
        config = bench_drone.Configuration(commands.send, None, start)
        last_nav = None
        data = None
        next_watchdog = start
        next_invalid_report = start

        def receive():
            nonlocal next_invalid_report
            packet = bench_drone.latest_packet(nav)
            if packet is None:
                return None
            try:
                return bench_drone.read_navdata(packet)
            except (ValueError, struct.error) as exc:
                now = time.monotonic()
                if now >= next_invalid_report:
                    print("Ignoring invalid navdata: %s; length=%d, first 16 bytes=%s"
                          % (exc, len(packet), packet[:16].hex()), file=sys.stderr,
                          flush=True)
                    next_invalid_report = now + 2
                return None

        print("Waiting for telemetry and configuration...", flush=True)
        while config.phase != "done" or data is None:
            now = time.monotonic()
            if now - start >= 10:
                raise TimeoutError("No usable telemetry/configuration within 10 seconds")
            if now >= next_watchdog:
                commands.send("COMWDG")
                next_watchdog = now + INTERVAL
            config.tick(now)
            ready, _, _ = select.select([nav], [], [], 0.05)
            if ready:
                received = receive()
                if received is not None:
                    data = received
                    last_nav = time.monotonic()
                    config.navdata(data["drone_state"]["command_mask"], last_nav)

        if time.monotonic() - last_nav > NAV_TIMEOUT:
            raise TimeoutError("Telemetry is stale; refusing takeoff")
        print(bench_drone.format_navdata(data), flush=True)
        check_state(data, before_takeoff=True)
        commands.send("FTRIM")
        takeoff_started = False
        try:
            deadline = time.monotonic() + TAKEOFF_SECONDS
            next_command = time.monotonic()
            print("Requesting takeoff. Press Ctrl-C to request landing early.", flush=True)
            takeoff_started = True
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_command:
                    commands.ref(True)
                    commands.send("COMWDG")
                    next_command = now + INTERVAL
                ready, _, _ = select.select([nav], [], [], min(
                    0.05, max(0, next_command - time.monotonic())))
                if ready:
                    received = receive()
                    if received is not None:
                        data = received
                        last_nav = time.monotonic()
                        check_state(data)
                if time.monotonic() - last_nav > NAV_TIMEOUT:
                    raise TimeoutError("Telemetry stopped during takeoff")
        finally:
            if takeoff_started:
                print("Requesting landing for 3 seconds; verify the drone is down.", flush=True)
                deadline = time.monotonic() + LAND_SECONDS
                while time.monotonic() < deadline:
                    commands.ref(False)
                    commands.send("COMWDG")
                    time.sleep(INTERVAL)
                print("Landing commands sent; landing was not confirmed.", flush=True)


def main():
    print("WARNING: This sends TAKEOFF and the drone can fly.")
    print("Use a clear area, keep people and hands away, and do not restrain the drone.")
    print("Connect to the drone's Wi-Fi and ensure it is level and ready.")
    try:
        if input("Type TAKEOFF to continue: ").strip() != "TAKEOFF":
            print("Cancelled.")
            return 1
        run_test()
    except KeyboardInterrupt:
        print("\nInterrupted.", file=sys.stderr)
        return 1
    except (EOFError, OSError, TimeoutError, ValueError, RuntimeError, struct.error) as exc:
        print("Motor test failed: %s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
