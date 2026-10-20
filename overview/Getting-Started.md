# Getting Started

> Build the published packages, run their tests, and try each piece on its own. Code: [repository root](https://github.com/Kane-Weng/NiFT-AV-shuttle)

## What you can run today

The stack is being published package by package. The vehicle constants, the CAN interface, the sensor nodes and the route planner are out. The controllers, the system launch and the CARLA simulation come later. Until then, each published node runs on its own, and you play its missing neighbours from the terminal.

```mermaid
flowchart LR
    subgraph you["You, in a terminal"]
        pubfix["ros2 topic pub<br/>/gnss/fix, /gnss/heading_deg"]
        pubgoal["ros2 topic pub<br/>/initialpose, /goal_pose"]
        py["python3<br/>create_command_frame()"]
    end
    pubfix --> tf[shuttle_tf_node]
    tf -->|"TF map → base_link"| echo1(["tf2_echo"])
    pubgoal --> wp[waypoint_node]
    wp -->|"/planned_path"| echo2(["ros2 topic echo"])
    py -->|"frame bytes"| cansend(["cansend vcan0"])
    cansend --> candump(["candump vcan0"])
```

Each row is one of the tries below. The square boxes are our nodes, and the rounded boxes are standard ROS and Linux tools.

## Prerequisites

- Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). The desktop install includes RViz, which the planner demo can use.
- `rosdep`, `colcon` and `pip` (`python3-rosdep`, `python3-colcon-common-extensions`, `python3-pip`).
- For the CAN try only, `can-utils` and the `vcan` kernel module.

## Build

The repository is the `src/` folder of a colcon workspace (see [[ROS Workspace Design]]).

```bash
mkdir -p ~/nift_ws && cd ~/nift_ws
git clone https://github.com/Kane-Weng/NiFT-AV-shuttle.git src
rosdep install --from-paths src --ignore-src --rosdistro humble -y
pip3 install -r src/nift_sensor/requirements.txt
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`rosdep` installs the ROS and system dependencies from each `package.xml`, including Lanelet2 and Open3D. `pip` installs the socket.io client that `beacon_node` needs, which has no rosdep key. CI runs the same steps.

> [!TIP]
> Every new terminal needs `source ~/nift_ws/install/setup.bash` before it can find our packages.

## Run the tests

```bash
cd ~/nift_ws
colcon test
colcon test-result --verbose
```

At commit `ff3848a` this runs 63 tests with no failures, and 4 skipped (the template copyright test in each package). To test one package, add `--packages-select <pkg>` to `colcon test`.

| Package | What the tests cover |
|---|---|
| `nift_control` | the CAN wire format, pinned to fixed bytes, encode and decode round trips, and the full steering range. Plus flake8 and pep257 |
| `nift_bringup`, `nift_sensor`, `nift_waypoint` | flake8 and pep257 style checks |

## Try each piece

### Vehicle constants (`nift_bringup`)

```bash
python3 -c "from nift_bringup.shuttle_config import ShuttleConfig; print(ShuttleConfig().wheel_base)"
```

It prints `2.082`, the shuttle's wheelbase in metres. See [[nift_bringup]].

### CAN frames (`nift_control`)

There is no control node yet, but the CAN encoder is a plain library. This builds a drive command (forward gear, no brake, pedal 10, steering +5.18°) and prints its ID and bytes.

```bash
python3 -c "from nift_control.dbw_interface.can_interface import Gear, create_command_frame; f = create_command_frame(Gear.FORWARD, 0, 10, 5.18); print(hex(f.id), bytes(f.data[:f.dlc]).hex(' '))"
```

```text
0x101 01 00 0a e2 07
```

The last two bytes are the steering value 2018, low byte first. [[dbw_interface]] explains the format. To see the same frame on a virtual CAN bus, create `vcan0`, watch it in one terminal and send the frame from another.

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set vcan0 up
candump vcan0                    # terminal 1
cansend vcan0 101#01000AE207     # terminal 2
```

> [!WARNING]
> Only send test frames on a virtual interface. On the shuttle's real bus, a drive command moves the vehicle.

To run the `ros2_socketcan` bridge against a virtual bus as well, use a `vxcan` pair as [[SocketCAN]] describes. A plain `vcan0` stays silent with the bridge's default settings.

### GNSS to TF (`shuttle_tf_node`)

Start the TF broadcaster, then pretend to be `beacon_node`. This fix sits exactly at the map origin, with the shuttle heading east.

```bash
ros2 launch nift_sensor shuttle_tf.launch.py                                                     # terminal 1
ros2 topic pub -r 5 /gnss/heading_deg std_msgs/msg/Float64 "{data: 90.0}"                         # terminal 2
ros2 topic pub -r 5 /gnss/fix sensor_msgs/msg/NavSatFix "{latitude: 42.3005, longitude: -83.6987}"  # terminal 3
ros2 run tf2_ros tf2_echo map base_link                                                           # terminal 4
```

```text
- Translation: [-1.041, 0.000, 0.000]
- Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
```

A compass heading of 90° is east, which is a yaw of 0 in the `map` frame. The fix belongs to the front antenna, so `base_link` sits 1.041 m behind it. See [[shuttle_tf_node]].

### LiDAR obstacles (`lidar_node`)

```bash
ros2 run nift_sensor lidar_node --ros-args -r __node:=lidar_node \
  --params-file $(ros2 pkg prefix nift_sensor)/share/nift_sensor/config/perception.yaml
```

The node starts and waits for a `PointCloud2` on `/scan`. It needs a LiDAR driver, a recorded bag or a simulator, and a TF transform from `base_link` to the cloud's `velodyne` frame. The `-r __node:=lidar_node` renames the node so that it matches the section name in `perception.yaml`. Without it, the node keeps its code defaults. See [[lidar_node]].

### GNSS beacons (`beacon_node`)

`beacon_node` needs access to the Octane server. Copy `nift_sensor/.env_example` to `nift_sensor/.env`, fill in the API key, the server URL and the two beacon IDs, then run the node. The node searches for `.env` upward from its own file. With `--symlink-install` that file resolves to the source folder, so the `.env` next to `.env_example` is found.

```bash
ros2 run nift_sensor beacon_node
```

Without an API key the node stops at startup with `MCITY_OCTANE_KEY not set`. The CARLA simulation will bring an Octane emulator, so the node can run without the real server. See [[beacon_node]].

### Route planning (`waypoint_node`)

The planner needs a Lanelet2 map. The Mcity map isn't published, but Lanelet2's own example map works.

```bash
MAP=$(ros2 pkg prefix lanelet2_maps)/share/lanelet2_maps/res/mapping_example.osm
ros2 run nift_waypoint waypoint_node --ros-args \
  -p map_file:=$MAP -p map_origin_lat:=49.0 -p map_origin_lon:=8.4
```

Start the echo in a second terminal first, then send a start and a goal from a third.

```bash
# terminal 2
ros2 topic echo /planned_path

# terminal 3
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 1139.1, y: 535.3}}}}"
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1117.1, y: 592.4}}}"
```

The path follows nine lanelets around a 90° bend, about 72 m long. In RViz, set the fixed frame to `map` and add `/planned_path` and the marker arrays to see it. Then "2D Pose Estimate" and "2D Goal Pose" do the same as the two commands. See [[waypoint_node]].

## Coming later

- **The trajectory controller.** Pure Pursuit steering, ADRC speed control and the safety filters, in [[nift_control]].
- **The system launch.** One command that starts the whole stack on the shuttle or in simulation, in [[nift_bringup]].
- **The CARLA simulation.** The bridge with its Octane emulator and virtual ECU, so the full stack drives without the shuttle.
- **The web dashboard.** A live map and operator controls through rosbridge.
