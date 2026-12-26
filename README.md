# Nexora One · LiDAR platform

**Major development branch** · Run `python -m apps` for mapping and goal navigation. Press R then G.
A mobile robotics project that explores how much navigation a small robot can do with three ultrasonic sensors, and what becomes possible with a 360° LiDAR scan.

## Simulation demos

| Mini · Sonar avoidance | Major · LiDAR navigation |
| --- | --- |
| [![Mini turns away from a crate](docs/demos/mini.gif)](https://raw.githubusercontent.com/jigar541patel/nexora-robotics/main/docs/demos/mini.mp4) | [![Major follows a planned route around obstacles](docs/demos/major.gif)](https://raw.githubusercontent.com/jigar541patel/nexora-robotics/main/docs/demos/major.mp4) |
| [**Watch Mini · 15 s**](https://raw.githubusercontent.com/jigar541patel/nexora-robotics/main/docs/demos/mini.mp4) | [**Watch Major · 16 s**](https://raw.githubusercontent.com/jigar541patel/nexora-robotics/main/docs/demos/major.mp4) |
| Three virtual ultrasonic sensors guide the turn. Watch the front range drop as the rover approaches the crate. | The rover builds a local map and follows an A* route to a goal eight metres from its starting point. |

The previews loop short excerpts. Open either MP4 for the full 720p MuJoCo run with live telemetry and the onboard camera view.

## Choose a rover

| Branch | What to try | Hardware status |
| --- | --- | --- |
| [mini](https://github.com/jigar541patel/nexora-robotics/tree/mini) | Steer a two-wheel rover or let it avoid crates using three sonar readings | ESP32 drive and camera firmware compiled, physical testing pending |
| [major](https://github.com/jigar541patel/nexora-robotics/tree/major) | Build an occupancy map, choose a goal and follow an A* route | MuJoCo simulation with a sensor-only ROS 2 preview |

Both versions run on a desktop without electronics. The `main` branch keeps both implementations together. The development branches share the codebase and select different defaults for `python -m apps`.

## Run a demo

Use Python 3.12 and a desktop with OpenGL. These commands use macOS or Linux shell syntax.

```sh
git clone https://github.com/jigar541patel/nexora-robotics.git
cd nexora-robotics
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m apps
```

On `main`, the launcher opens Mini. Press **Enter**, then **P** to start avoidance. **Space** disarms it. For the LiDAR demo run `python -m simulation.view3d` and press **R**, then **G** to navigate around the crates. Press **H** to return home.

## How it works

- [Mini controller](core/mini.py) takes three distances and returns wheel demands. The simulator and [Wi-Fi adapter](hardware/mini_link.py) expose the same drive interface. The ESP32 expires commands after 250 ms plus loop delay.
- [Local navigation](core/navigation.py) combines motion estimates with scan matching, updates a 10 cm occupancy grid and replans around inflated obstacles. The map can drift without global loop closure.
- [Camera processing](vision/crates.py) highlights amber regions with OpenCV. It can flag similar colours and does not steer either rover.

Run `python -m unittest discover` to test both platforms. The UDP test needs local loopback access. See the [assembly manual](docs/Nexora-Mini-assembly.pdf) before connecting motors. The ₹5,000 figure is a design target.


## Mini · ₹5,000 target

Run `.venv/bin/python -m apps.mini` after installing the dependencies below. Press Enter then P for obstacle avoidance. See the [Mini setup guide](docs/mini.md) for controls, firmware, wiring and switching to hardware.

## 2D simulator

Run the 2D rover simulator with Python 3.12 from the project root.

```sh
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m simulation.world
```

The rover starts on patrol. Use W/S to drive forward or reverse and A/D to steer.
Arrow keys also work. Steering or driving takes over from patrol. An orange ring
means the rover is blocked. Reverse or turn away to continue.

P toggles patrol. The rover heads to the nearest visible waypoint or returns
to spawn if all are obstructed. Space pauses or resumes. R resets to the
initial patrol. Esc closes the window.

Run tests with `.venv/bin/python -m unittest tests.test_world`.

## 3D warehouse

After installing requirements, launch the MuJoCo version in a desktop session.

```sh
.venv/bin/python -m simulation.view3d
```

The rover starts in autonomous mode. C cycles through chase, elevated and
overhead views. L toggles the laser overlay. P switches between automatic and
manual driving. WASD or arrows take manual control, Space pauses, R resets,
and Esc exits. Manual control bypasses avoidance.

The two motorized wheels drive a free rigid body with low-friction caster
supports. A simulated 360-degree scanner casts 180 rays at 50 Hz with an
8 m limit. The display shows every fourth ray that hits something. Distance
is measured from the sensor center. The controller slows for obstacles in
the driving corridor, then turns toward the clearer side until it can proceed.
Free roaming may repeat paths. Selecting a goal activates the map planner.
The scanner is idealized and only sees objects intersecting its scan plane.

Run both versions' tests without a display using
`.venv/bin/python -m unittest discover`.

### Mapping and goals

Launch the updated 3D viewer and press R then G to try an 8 m trip around
the central crates. H returns to the initial position. Click the top-right
map to choose a custom goal. WASD cancels tracking and P resumes free roaming
from goal mode. R clears the map and restarts. The camera panel below the
map marks amber regions using HSV thresholds, which depend on lighting.
Detections are for display only. Navigation uses LiDAR.

White shows the estimated rover pose, teal the route, and red the goal.
Gold marks obstacles, gray surveyed floor, and dark cells unknown space.
A* replans at 10 Hz, inflates obstacles by 0.6 m and penalizes unknown
space but permits traversal. Pick another goal if the planner reports
No route. Unseen walls may make a goal unreachable as mapping progresses.

Local SLAM combines encoder displacement and gyro rotation with laser
scan matching against a 24 m square occupancy grid at 10 cm resolution.
The origin is the starting axle center, +X forward and +Y left. The grid
is fixed, in memory only, with no global loop closure. Drift can accumulate.

### Optional ROS 2 sensor preview

On a ROS 2 computer with rclpy, sensor_msgs, geometry_msgs, nav_msgs,
NumPy and OpenCV available in the same Python environment, run
`python3 -m hardware.ros_preview` from this directory. MuJoCo is unnecessary
for the preview. Use recorded data or sensor streams with drives disabled.
The adapter assumes a level, forward-aligned 360-degree laser centered over
the axle, metric odometry and a stationary startup. It uses arrival order,
without time synchronization or frame transforms.

| Topic | Message | Direction |
| --- | --- | --- |
| /odom | Odometry | input |
| /scan | LaserScan | input |
| /camera/image_raw/compressed | CompressedImage | input |
| /goal_pose | PoseStamped in nexora_start | input |
| /nexora/map | OccupancyGrid | output |
| /nexora/marked/compressed | CompressedImage | output |

Set the RViz fixed frame to nexora_start. Goal commands are logged only.
No motor driver is included. Hardware integration still needs measured
sensor offsets, footprint and drive calibration, timestamp and dropout
handling, independent stopping controls and physical validation.
