# External Dependencies

> The drivers, servers, libraries and data that the stack relies on but doesn't contain. Where each one plugs into our code, and where it comes from.

## 1. Functionality

Our packages cover the autonomy logic, from a GNSS fix to a CAN frame, plus the simulator and the operator tools. Everything at the edges comes from outside. A driver turns the LiDAR's packets into a ROS point cloud, a server reports the GNSS antennas, a bridge writes our CAN frames to the bus, and a browser draws the dashboard. None of them has code in this repository, but the stack can't drive without them. This page lists each one, says what it feeds, and how to get it.

## 2. Design

### 2.1 Where they plug in

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/external-deps-plug-in-dark.svg">
  <img alt="Where the drivers, servers and libraries from outside plug into our nodes" src="images/diagrams/external-deps-plug-in-light.svg">
</picture>

<sub>Each pair is one dependency from outside and the code of ours that talks to it. [[Reading the Diagrams]] has the full key.</sub>

The camera driver isn't drawn, because no node uses images yet.

1. **GNSS.** Two RTK antennas on the shuttle report their positions to Mcity's Octane server. [[beacon_node]] connects to Octane as a socket.io client and turns the reports into `/gnss/*` topics.
2. **LiDAR.** A driver publishes each scan as a `sensor_msgs/PointCloud2` on `/scan`, in the `velodyne` frame. [[lidar_node]] turns it into obstacles.
3. **Lanelet2.** [[waypoint_node]] imports it to load the HD map and route on it. [[shuttle_tf_node]] and [[localization_node]] use its UTM projector to turn latitude and longitude into map coordinates.
4. **CAN.** [[trajectory_controller]] publishes `can_msgs/Frame` messages built by [[dbw_interface]]. `ros2_socketcan` writes them to the CAN bus, where the drive-by-wire ECU acts on them.
5. **The dashboard.** `rosbridge_websocket` joins the ROS graph and serves it to the browser over a WebSocket. The dashboard is our own React app, built with Node.js and npm packages.
6. **CARLA.** [[carla_bridge_node]] drives a CARLA server through its Python client, over CARLA's RPC port. CARLA is optional. The kinematic simulator needs none of it.

### 2.2 The dependencies

<details>
<summary>All dependencies, with source and how they are installed</summary>

| Dependency | Used by | Source | Installed by |
|---|---|---|---|
| `ros2_socketcan` | `/to_can_bus` on the shuttle | apt, `ros-humble-ros2-socketcan` | rosdep, from `nift_bringup/package.xml`. Used as is, never copied in |
| `can_msgs` | message type of `/to_can_bus` | apt | rosdep |
| LiDAR driver | `/scan` into `lidar_node` | to be written | not part of the repo |
| Camera driver | nothing yet | to be written | not part of the repo |
| GNSS antennas and Octane | socket.io into `beacon_node` | Mcity infrastructure | settings in `nift_sensor/.env` |
| `python-socketio`, `python-dotenv` | `beacon_node` | pip | `nift_sensor/requirements.txt` |
| `aiohttp` | the simulators' GNSS emulator, `nift_bringup`'s preflight tests | pip | `nift_carla/requirements.txt` |
| Lanelet2 | `waypoint_node`, `shuttle_tf_node`, `localization_node`, the simulators | apt (`lanelet2`) | rosdep |
| Lanelet2 example maps | the planner demo in [[waypoint_node]] | apt, `ros-humble-lanelet2-maps` | by hand |
| Open3D, scikit-learn, SciPy, NumPy | `lidar_node` | apt | rosdep |
| pyproj, Matplotlib, Tk, Pillow | the test tools in `nift_control` and `nift_carla` | apt | rosdep |
| `robot_state_publisher`, `xacro`, RViz | the robot model and the operator view | apt | rosdep |
| Qt 5, `rviz_common`, `pluginlib` | `nift_rviz_plugins` | apt | rosdep |
| `rosbridge_server` | `nift_web` | apt, `ros-humble-rosbridge-server` | rosdep, from `nift_web/package.xml` |
| Node.js 20 or newer | building and serving the dashboard | [nodejs.org](https://nodejs.org) or a package manager | by hand |
| React, roslib, Leaflet, proj4, Recharts, Tailwind CSS, Vite | the dashboard | npm | `npm ci` in `nift_web_frontend`, pinned by `package-lock.json` |
| OpenStreetMap tiles | the dashboard's map background | fetched by the browser at runtime | nothing to install |
| CARLA 0.9.15 server | `carla_bridge_node` | Docker image, see [[nift_carla]] | by hand, optional |
| CARLA Python client (`carla==0.9.15`) | `carla_bridge_node` and the CARLA tools | pip | `nift_carla/requirements-carla.txt`, optional |
| Mcity Digital Twin | the CARLA world, and the source of our map | [mcity/mcity-digital-twin](https://github.com/mcity/mcity-digital-twin), MIT License | Git LFS, by hand, optional |

</details>

### 2.3 ros2_socketcan

`ros2_socketcan` from the Autoware Foundation bridges ROS 2 topics and Linux SocketCAN. Its sender writes each frame from `to_can_bus` to `can0`, and its receiver publishes incoming frames on `from_can_bus`. We install it from apt and keep its defaults. The `can` component of [[nift_bringup]] starts it on the shuttle and stops the whole launch if the interface can't be opened. [[SocketCAN]] explains the bridge, the interface setup and how to test it with virtual CAN interfaces, and [[Kvaser CAN Adapter]] the USB adapter behind `can0`.

### 2.4 LiDAR driver

*To be written.* What the stack expects from the driver is already fixed by `lidar_node`.

- A `sensor_msgs/PointCloud2` with x, y and z fields on `/scan`. The topic is the `input_topic` parameter of `lidar_node`.
- The cloud's frame is `velodyne`, set by the `lidar_frame` parameter. The URDF in [[shuttle_description]] provides the transform from `base_link` to that frame, which `lidar_node` uses to correct the sensor's tilt.

<!-- Kane: sensor model, driver package and version, network setup, launch arguments, scan rate, mounting. -->

### 2.5 Camera driver

*To be written.* No node subscribes to camera images yet.

<!-- Kane: camera model, driver package, topics and frames, what the images are used for. -->

### 2.6 GNSS antennas and the Octane server

The shuttle carries two RTK GNSS antennas, one at the front and one at the rear. Mcity's Octane server tracks them and streams their positions over socket.io. `beacon_node` logs in with an API key, joins the beacon channel and keeps only the two IDs from its settings. The connection settings come from environment variables, usually in `nift_sensor/.env`. [[GNSS RTK]] explains RTK, Octane and socket.io, and [[beacon_node]] explains the node.

*To be written:* the receiver hardware and how it reaches the server.

<!-- Kane: receiver model, antennas, correction source, update rate, how the beacons report to Octane. -->

> [!NOTE]
> Without Octane access, `beacon_node` can't run on real data. Both simulators bring an Octane emulator that speaks the same protocol, so the node runs unchanged in simulation.

### 2.7 Lanelet2 and the maps

Lanelet2 is a C++ library for HD maps with Python bindings, installed from apt. We use its UTM projector, its map loader (`lanelet2.io`) and its routing. [[Lanelet2 Routing]] explains how routing works.

> [!IMPORTANT]
> Every node that projects creates its own `UtmProjector`. They must all use the same map origin, or their `map` frames won't line up. The launch passes the origin from [[nift_common]] to each of them.

The repository's `maps/` folder ships one map, `lanelet2_odr2024.osm`, the default on the shuttle and in simulation. We converted its 507 lanelets from the 2024 OpenDRIVE road description of the [Mcity Digital Twin](https://github.com/mcity/mcity-digital-twin). The twin is published under the MIT License, and its notice is reproduced in [`maps/README.md`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/maps/README.md). Lanelet2's own example map from `ros-humble-lanelet2-maps` works for trying the planner on its own.

### 2.8 rosbridge and the dashboard

`rosbridge_websocket`, from the apt package `ros-humble-rosbridge-server`, is a ROS node that also opens a WebSocket on port 9090. The browser talks JSON to it through roslib, the JavaScript client. [[rosbridge]] explains the protocol.

The dashboard in `nift_web_frontend` is a React app in TypeScript. It needs Node.js 20 or newer to build and serve it, and `npm ci` installs its packages from `package-lock.json`. Leaflet draws the map, proj4 converts between latitude and longitude and our map frame, Recharts draws the speed chart, and Tailwind CSS styles the page. The browser loads the map background from OpenStreetMap's public tile servers while it runs, so the map needs internet access, and heavy use should follow OpenStreetMap's tile usage policy. [[nift_web]] covers the app.

### 2.9 CARLA

CARLA is an open source driving simulator built on Unreal Engine. It runs as a server, and our bridge is its client. Both must be version 0.9.15, because the digital twin's content is built for it. The server needs an NVIDIA GPU with at least 6 GB of memory, and we run it in Docker. The Python client comes as a pip wheel for x86_64 and Python up to 3.10, so it doesn't install on an ARM machine such as the shuttle's computer. [[CARLA]] explains the simulator, and [[nift_carla]] the server images and their setup.

## 3. References

- [ros2_socketcan](https://github.com/autowarefoundation/ros2_socketcan)
- [Lanelet2](https://github.com/fzi-forschungszentrum-informatik/Lanelet2)
- [python-socketio](https://python-socketio.readthedocs.io/)
- [rosbridge_suite](https://github.com/RobotWebTools/rosbridge_suite) and [roslibjs](https://github.com/RobotWebTools/roslibjs)
- [CARLA 0.9.15 documentation](https://carla.readthedocs.io/en/0.9.15/)
- [Mcity Digital Twin](https://github.com/mcity/mcity-digital-twin)
- [OpenStreetMap tile usage policy](https://operations.osmfoundation.org/policies/tiles/)
