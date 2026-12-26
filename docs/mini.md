# Nexora One Mini

[Printable assembly guide](Nexora-Mini-assembly.pdf) · [Power wiring](mini-wiring-2.png) · [Motor and sensor wiring](mini-wiring-3.png)
![Mini simulator and sonar console](mini.png)

## Run on the Mac

From the project root, install requirements in the Python 3.12 virtual environment
described in the README and run `.venv/bin/python -m apps.mini`. This starts
disarmed, in simulation, with hardware disabled. Press Enter with WASD released,
then P for automatic avoidance. W/S drive, A/D turn, and manual input takes
over from auto. Space disarms. Esc exits. Losing window focus disarms too.

The camera overlay detects amber regions. It does not steer the robot.
Three simulated sonar cones point left 40°, forward and right 40°. Each
returns the nearest of seven rays, up to 4 m. The simulated 65 mm wheels,
140 mm track and 0.26 m/s full speed are estimates. The displayed percentages
are commands, not measured speeds. A physical kit may have different wheels,
a single caster and different mass distribution. There is no rear sensing,
cliff sensing, encoder feedback, SLAM or goal tracking in Mini mode.

## First build

Start with a classic ESP32-WROOM-32 DevKit, DRV8833 breakout, two geared
motors on the 2WD chassis, three HC-SR04s, independent switched motor power,
regulated USB power for the board, regulated 5 V sonar power, level conversion,
wiring and mounting hardware. The AI Thinker ESP32-CAM with PSRAM and
OV2640 is optional. No Pi, LiDAR, IMU or encoders are required by this version.
The ₹5,000 figure is a design target, not a verified checkout total.

Check your particular motor's stall current at pack voltage against the
[driver](https://www.ti.com/product/DRV8833) and carrier limits. Check motor
voltage, battery current, regulator capacity and connector polarity before
powering up. Use a suitable fuse and an accessible motor supply disconnect.
Do not run motors from the ESP32 supply. Join logic and driver grounds.
Ensure the driver defaults to off at reset, using hardware input pull-downs
and checking the carrier's sleep configuration. Do not float nSLEEP.

| Function | Classic ESP32 GPIO |
| --- | --- |
| Left DRV8833 AIN1, AIN2 | 25, 26 |
| Right DRV8833 BIN1, BIN2 | 27, 14 |
| Left trigger, divided echo | 16, 17 |
| Front trigger, divided echo | 18, 19 |
| Right trigger, divided echo | 21, 22 |

Never connect a 5 V echo directly to an ESP32 pin. Use a 5 V to 3.3 V
logic level converter or a suitable divider on **each** echo line.
See [HC-SR04 signal levels](https://learn.adafruit.com/ultrasonic-sonar-distance-sensors/pinouts).
The camera uses its own separate board and firmware.

## Build and provision

Install PlatformIO separately from the runtime dependencies. Use the same
shell for the following commands. The build steps do not write to a board.

```sh
.venv/bin/python -m pip install platformio==6.2.0
export PLATFORMIO_CORE_DIR="$PWD/.pio-core"
.venv/bin/pio run -d hardware/mini
.venv/bin/pio run -d hardware/mini_cam
.venv/bin/pio device list
```

With motor power disconnected, substitute your actual board port for PORT.
Connect only the intended board. Flashing replaces its existing firmware.

```sh
.venv/bin/pio run -d hardware/mini -t upload --upload-port PORT
.venv/bin/pio device monitor -p PORT -b 115200
```

Reset the drive board and read the generated 16-character password in
the monitor. Keep it private. Join Nexora-Mini on the Mac. The network
is for isolated testing. Any associated client could send commands or
view camera images. Do not bridge it to other networks.

For the optional camera, repeat the upload with hardware/mini_cam and
its own programmer port. In its 115200 serial monitor enter the drive
board's password followed by Enter. Read the printed capture URL after
reboot. The IP may change. Use that URL in place of the example below.
The camera polls JPEG snapshots independently from the control loop.

```sh
.venv/bin/python -m apps.mini --enable-hardware
# Or include the optional camera
.venv/bin/python -m apps.mini --enable-hardware --camera http://192.168.4.2/capture
```

## Bench checks before floor tests

1. The app still starts in simulation. M switches modes and clears arming.
   Confirm HARDWARE and check each distance against a flat target. A zero
   or missing echo disarms. Open spaces or soft surfaces can cause this.
2. Raise and secure the chassis with wheels clear. With the disconnect
   reachable, apply motor power. Enter arms only with valid clear readings.
   Briefly test W, S, A and D. Check wheel direction and stop with Space.
3. Verify Space, M, loss of focus, sensor loss, and Wi-Fi disconnect stop
   wheel drive. The controller expires commands after 250 ms plus loop delay.
   Motors can coast. These software stops cannot replace a physical cutoff.
4. Only after these checks, test on a clear level floor away from stairs,
   pets and people. Keep the rover in sight. Reverse has no obstacle coverage.
   Measure stopping distance and adjust speed and thresholds before auto.

## Software boundaries

- core/mini.py owns the Pilot and Drive protocol. A backend accepts left and
  right normalized demands and returns left, front, right distances in metres.
  close() must request zero drive. Switching discards old readings and commands.
- simulation/mini.py implements that protocol with MuJoCo. hardware/mini_link.py
  implements it over UDP on 192.168.4.1 port 4210. The first exchange sends
  zero. Replies echo a request ID and issue a single-use ticket. Missing or
  mismatched replies drop the ticket and disarm. This is not authentication.
- hardware/mini/src/main.cpp owns PWM limits, staggered sonar sampling and
  independent motor interlocks. The desktop makes steering decisions. No
  echo on real hardware stops motion, unlike the simulator's ideal max range.
- hardware/camera.py supplies optional RGB frames. Add encoders or an IMU
  through a versioned telemetry extension and calibrate before using metric
  navigation. Keep full scans separate from the three sonar readings.
- Run `.venv/bin/python -m unittest discover` with localhost UDP permitted.
