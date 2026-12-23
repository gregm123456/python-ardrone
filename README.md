<a href="https://flattr.com/submit/auto?user_id=venthur&url=http%3A%2F%2Fgithub.com%2Fventhur%2Fpython-ardrone" target="_blank"><img src="http://api.flattr.com/button/flattr-badge-large.png" alt="Flattr this" title="Flattr this" border="0"></a>

[![Video of the drone in action](https://img.youtube.com/vi/2HEV37GbUow/0.jpg)](https://www.youtube.com/watch?v=2HEV37GbUow "Click to go to the video.")

A video of the library controlling a drone in action (click to jump to the video).

Getting Started:
----------------

```python
>>> import libardrone
>>> drone = libardrone.ARDrone()
>>> # You might need to call drone.reset() before taking off if the drone is in
>>> # emergency mode
>>> drone.takeoff()
>>> drone.land()
>>> drone.halt()
```

The drone's property `image` contains always the latest image from the camera.
The drone's property `navdata` contains always the latest navdata.

Bench viewer for AR.Drone 1.0:
-----------------------------

For a grounded drone, `bench_drone.py` uses Python 3 and the repository's
navdata and original AR.Drone 1.0 video decoder. It sends configuration,
video-selection and watchdog commands, but has **no flight or motor controls**.
It reports battery, orientation, altitude, velocity and motor/emergency flags.
The original pure-Python video decoder can be slow.

1. Remove the propellers, place the drone securely on a bench, and power it on.
2. Join its open Wi-Fi network (for example `ardrone_227807`) in macOS Wi-Fi
   settings. This will normally disconnect your computer from the internet.
   The network is unencrypted; other nearby devices may be able to connect.
3. In a terminal in this repository, run:

       python3 bench_drone.py

   A Tk window displays the front camera and telemetry prints in the terminal.
   Resize the window to scale the video while preserving its aspect ratio.
   Use `python3 bench_drone.py --camera bottom` for the downward camera, or
   `python3 bench_drone.py --no-video` for telemetry without Tk. Close the
   window or press Ctrl-C to stop. If Tk is missing, use a Python installation
   that includes Tk, or use `--no-video`.
   Camera selection is requested at startup; the drone must acknowledge its
   configuration before the camera setting is sent. The stream may briefly
   show the previous camera while switching.

The viewer assumes the drone's usual address, `192.168.1.1`. If no telemetry
arrives, check Wi-Fi association and that the drone has finished booting.
Camera selection and video depend on the drone's firmware and camera hardware.
This project was originally tested with firmware 1.5.1; the viewer has not been
verified on every firmware version. A failed motor can be reported in telemetry;
do not attempt flight with it. The library's `at_pwm` motor function is a stub
and cannot control individual motors.

Motor test for AR.Drone 1.0:
----------------------------

`python3 motor_test.py` requests takeoff for two seconds, then sends landing
commands for three seconds. **The drone can take off and fly.** Use a clear
area, keep people and hands away, and do not restrain the drone. Connect to
its Wi-Fi, place it level, and type `TAKEOFF` at the confirmation prompt.
Press Ctrl-C to request landing early. Keep the drone in sight: landing is not
confirmed and a lost connection can prevent commands from reaching it.

The script requires telemetry and refuses to start if the drone reports an
emergency, motor fault, low battery, excessive tilt, or that it is already
flying. It does not clear emergency states or override motor safety checks.
The firmware may decline takeoff, so sending commands does not prove that the
motors turned. Do not run this alongside the bench viewer or another controller.
Invalid telemetry packets are reported and ignored; if valid telemetry does not
arrive, the script times out rather than taking off.


Demo:
-----

There is also a demo application included which shows the video from the drone
and lets you remote-control the drone with the keyboard:

    RETURN      - takeoff
    SPACE       - land
    BACKSPACE   - reset (from emergency)
    a/d         - left/right
    w/s         - forward/back
    1,2,...,0   - speed
    UP/DOWN     - altitude
    LEFT/RIGHT  - turn left/right

Here is a [video] of the library in action:

  [video]: http://youtu.be/2HEV37GbUow

Repository:
-----------

The public repository is located here:

  git://github.com/venthur/python-ardrone.git


Requirements:
-------------

This software was tested with the following setup:

  * Python 2.6.6
  * Psyco 1.6 (recommended)
  * Pygame 1.8.1 (only for the demo)
  * Unmodified AR.Drone firmware 1.5.1


License:
--------

This software is published under the terms of the MIT License:

  http://www.opensource.org/licenses/mit-license.php

