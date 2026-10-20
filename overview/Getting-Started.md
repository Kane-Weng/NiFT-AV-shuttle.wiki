# Getting Started

> Build the stack, run its tests, and drive the shuttle in simulation on a laptop, in CARLA or on the real vehicle. Code: [repository root](https://github.com/Kane-Weng/NiFT-AV-shuttle)

## 1. Three ways to drive

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/getting-started-paths-dark.svg">
  <img alt="Build once, pick a vehicle with a profile, then drive from RViz or the browser" src="images/diagrams/getting-started-paths-light.svg">
</picture>

<sub>Every path starts with the same build and the same launch file. Only the profile changes.</sub>

The whole stack starts from one launch file, `system.launch.py` in [[nift_bringup]], and a **profile** says what runs. All three paths use the same autonomy nodes. Only the vehicle side changes.

| Profile | Vehicle | Needs |
|---|---|---|
| `sim_kinematic` | [[kinematic_sim_node]], a speed model and a bicycle model | Nothing beyond the build. No GPU, no LiDAR, so no obstacle detection |
| `sim` | [[carla_bridge_node]] in a CARLA world of the test track | A CARLA 0.9.15 server and an NVIDIA GPU with at least 6 GB |
| `shuttle` | the real shuttle | The shuttle, its CAN link, access to the GNSS server and a Lanelet2 map of your site |

Start with `sim_kinematic`. It runs the full chain, from GNSS to CAN frames, in a few seconds on any laptop.

## 2. Prerequisites

- Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html), the desktop install, which includes RViz.
- `rosdep`, `colcon` and `pip` (`python3-rosdep`, `python3-colcon-common-extensions`, `python3-pip`).
- For the web dashboard only, Node.js 20 or newer.
- For CARLA only, Docker with the NVIDIA Container Toolkit. [[Docker and GPU]] explains the setup.

The shuttle's onboard computer runs a newer Ubuntu and keeps ROS 2 Humble in a container. [[Docker and GPU]] explains that setup, which works on any machine without Ubuntu 22.04.

## 3. Build

The repository is the `src/` folder of a colcon workspace (see [[ROS Workspace Design]]).

```bash
mkdir -p ~/nift_ws && cd ~/nift_ws
git clone https://github.com/Kane-Weng/NiFT-AV-shuttle.git src
rosdep install --from-paths src --ignore-src --rosdistro humble -y
pip3 install -r src/nift_sensor/requirements.txt -r src/nift_simulation/nift_carla/requirements.txt
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`rosdep` installs the ROS and system dependencies from each `package.xml`, among them Lanelet2, Open3D, `ros2_socketcan` and the rosbridge server. `pip` installs the few Python libraries with no rosdep key: the socket.io client of `beacon_node` and the web server of the simulator's GNSS emulator. CI runs the same steps. [[External Dependencies]] lists everything.

> [!TIP]
> Every new terminal needs `source ~/nift_ws/install/setup.bash` before it can find our packages.

## 4. Run the tests

```bash
cd ~/nift_ws
colcon test
colcon test-result --verbose
```

The tests need no hardware and no simulator. Some of `nift_bringup`'s tests read files from `nift_carla`, so build the whole workspace and source it first, as above. To test one package, add `--packages-select <pkg>` to `colcon test`. Each package page lists what its tests cover.

## 5. Drive in simulation without a GPU

```bash
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic
```

This starts the kinematic simulator, `beacon_node` against the simulator's GNSS emulator, `shuttle_tf_node`, `waypoint_node`, `trajectory_controller`, the robot model and RViz. The launch first prints its plan and the preflight checks. Planning and control start once `beacon_node` logs `auth_ok`.

1. In RViz, pick **2D Goal Pose** and click a point on a road of the map. A smooth path appears.
2. In the **Navigation** panel, press **Start Navigation**. The shuttle drives the path and stops at the goal.

The shuttle starts at a fixed spawn on the test track, and the map is `lanelet2_odr2024.osm` from the repo's `maps/` folder. A few variants are worth knowing.

```bash
ros2 launch nift_bringup system.launch.py                                          # list the profiles
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic dry_run:=true     # plan and checks only
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic localization:=ekf # pose from the filter
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic time_factor:=5    # five times real time
```

With `localization:=ekf`, [[localization_node]] publishes the pose instead of [[shuttle_tf_node]], and the controller follows the filter's status. [[launcher]] explains every profile and argument, and `ros2 run nift_bringup launcher` picks them in a window.

## 6. Watch it on the web dashboard

Add `web:=true` to any launch. It starts rosbridge on port 9090. Then start the dashboard in a second terminal and open http://localhost:5173 in a browser.

```bash
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic web:=true   # terminal 1
cd ~/nift_ws/src/nift_web_frontend && npm ci && npm run dev                 # terminal 2
```

The map shows the shuttle, the route and the goal. **Set Goal** and **Start Navigation** do the same as in RViz. [[nift_web]] explains each panel.

## 7. Drive in CARLA

CARLA runs as a server in Docker, with the digital twin of the test track loaded. [[CARLA]] explains how the simulator works, and [[nift_carla]] has the server setup step by step. The stack needs the CARLA client too.

```bash
pip3 install -r src/nift_simulation/nift_carla/requirements-carla.txt      # carla==0.9.15 client
ros2 launch nift_bringup system.launch.py profile:=sim ego_blueprint:=vehicle.nissan.micra
```

The profile adds `lidar_node`, so the shuttle now stops for obstacles. Our own server image has the shuttle built in as a CARLA vehicle, but it is built from source and not published. The stock CARLA image doesn't have it, so `ego_blueprint:=vehicle.nissan.micra` drives CARLA's Nissan Micra instead, with a steering map that gives it the shuttle's turning circle.

> [!NOTE]
> The shipped map is generated from the twin's 2024 road network, the same world the stock image loads, so the lanes in CARLA and in the map line up.

## 8. On the shuttle

```bash
ros2 launch nift_bringup system.launch.py profile:=shuttle
```

The real vehicle needs two things the simulator provides by itself. `can0` must be up at 500 kbit/s (see [[SocketCAN]] and [[Kvaser CAN Adapter]]). And `nift_sensor/.env` must hold the GNSS server's address, key and beacon IDs, copied from `.env_example`. The preflight checks test both and stop the launch with the fix when one is missing. The map is the same `lanelet2_odr2024.osm` as in simulation.

> [!CAUTION]
> On the shuttle, Start Navigation moves a real vehicle. Keep a safety driver at the physical emergency stop. The E-STOP buttons in RViz and on the dashboard latch the drive-by-wire E-stop over CAN, but they are still software.

## 9. Try one piece at a time

<details>
<summary>One component alone, a CAN frame by hand, the planner on an example map</summary>

Any component can run alone. This starts only the kinematic simulator and `beacon_node`, so you can watch the GNSS topics.

```bash
ros2 launch nift_bringup system.launch.py profile:=none mode:=sim sim_backend:=kinematic gnss:=true
ros2 topic echo /gnss/fix
```

The CAN encoder is a plain library. This builds a drive command (forward gear, no brake, pedal 10, steering +5.18°) and prints its ID and bytes.

```bash
python3 -c "from nift_control.dbw_interface.can_interface import Gear, create_command_frame; f = create_command_frame(Gear.FORWARD, 0, 10, 5.18); print(hex(f.id), bytes(f.data[:f.dlc]).hex(' '))"
```

```text
0x101 01 00 0a e2 07
```

The last two bytes are the steering value 2018, low byte first. [[dbw_interface]] explains the format, and [[SocketCAN]] shows how to send it on a virtual CAN bus.

The planner also runs on Lanelet2's own example map, with no shuttle data at all. [[waypoint_node]] has the commands under Running and testing. Every node page has such a section.

</details>
