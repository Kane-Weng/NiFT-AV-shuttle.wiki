# System Architecture

> How the NiFT shuttle stack is split into ROS 2 packages and nodes, and how data flows from the sensors to the CAN bus. Code: [repository root](https://github.com/Kane-Weng/NiFT-AV-shuttle)

## 1. Functionality

The shuttle has to turn raw sensor data into gear, brake, throttle and steering commands many times per second. The stack splits this job into small ROS 2 nodes. Each node does one job and talks to the others over typed topics. So each part can be tested on its own, and a simulator can replace the hardware without touching the autonomy code.

This page shows the whole stack. Every package in it is published, and each one has its own page.

<details>
<summary><b>New to ROS 2?</b></summary>

A node is a program that does one job. Nodes exchange typed messages over named topics. One node publishes to a topic, and any number of nodes can subscribe to it. Most autonomy stacks follow the same order. Sensing and localization work out where the vehicle is and what is around it. Planning picks a path. Control follows that path. Actuation turns the commands into motion. [[ROS Workspace Design]] explains how our packages, parameters and topics are organized.

</details>

## 2. Design

### 2.1 The node graph

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/system-node-graph-dark.svg">
  <img alt="Node graph in four stages: sensing and localization, planning, control, actuation" src="images/diagrams/system-node-graph-light.svg">
</picture>

<sub>Read from left to right. Each numbered stage is one step from the sensors to the wheels. The arrows above the stages carry the pose and sensor topics forward. [[Reading the Diagrams]] explains every shape and arrow.</sub>

1. **Sensing and localization.** [[beacon_node]] reads the front and rear GNSS antennas from the Octane server. It checks the feed, drops late, stuck or inconsistent positions, and publishes the position, heading and speed on `/gnss/*`, plus the raw feed for recording. One of two nodes then turns the GNSS data into the TF transform `map → base_link`, the shuttle's pose on the flat map (see the next section). [[lidar_node]] turns each LiDAR scan into 2D obstacle polygons on `/obstacles`.
2. **Planning.** [[waypoint_node]] waits for a goal from the operator, in RViz or on the web dashboard. It takes the start from `/gnss/fix` and the heading from TF, since the shuttle has no wheel odometry. It routes on a Lanelet2 HD map to the goal, smooths the route and publishes `/planned_path`.
3. **Control.** [[trajectory_controller]] follows the path. It steers with Pure Pursuit, sets the speed with ADRC and slows down or stops for obstacles through a safety filter. It reads the speed, the obstacles and the pose straight from stage 1. It reports its state on `/nav_telemetry` for the operator panels, which is feedback and so isn't drawn.
4. **Actuation.** The controller packs its commands into CAN frames with [[dbw_interface]] and publishes them on `/to_can_bus`. `ros2_socketcan` writes them to the CAN bus, where the drive-by-wire ECU moves the shuttle.

### 2.2 Who publishes the pose

Two nodes can publish `map → base_link`, and the launch picks one with the localization mode.

| Mode | Publishes `map → base_link` | What the controller does |
|---|---|---|
| `direct` (default) | [[shuttle_tf_node]], one transform per GNSS pair | stops when `/gnss/vel` goes quiet |
| `ekf` | [[localization_node]], a filter that predicts the pose to now and bridges short GNSS gaps | follows `/localization/status`: it needs OK to start, caps the speed while DEGRADED, and goes to SAFE_STOP on LOST |
| `shadow` | [[shuttle_tf_node]] | as in `direct`. The filter runs beside it for recording only |

Both nodes project with the same map origin, and both account for the 1.8° between true north and the map's grid north. [[Localization Filter]] explains the filter, and [[Coordinate Frames and TF2]] the projection.

### 2.3 Main topics

The graph shows who sends what to whom. This table shows what one message looks like. The examples tell one small story. The shuttle is 34 m east and 12 m north of the map origin, facing east at 2.5 m/s, with a box 6 m ahead, on its way to a goal.

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/gnss/fix` | `lat 42.30061, lon −83.69827` | The front antenna's position on Earth, in degrees | `sensor_msgs/NavSatFix` |
| `/gnss/heading_deg` | `90.0` | Facing east (0 is true north, clockwise) | `std_msgs/Float64` |
| `/gnss/vel` | `twist.linear.x: 2.5` | Driving at 2.5 m/s, about 9 km/h | `geometry_msgs/TwistStamped` |
| TF `map → base_link` | `x 34.0, y 12.0, yaw −1.8°` | The shuttle's pose in metres on the flat map. True east is 1.8° clockwise of the map's x axis here | `tf2_msgs/TFMessage` |
| `/localization/status` | level OK, `age_s 0.08` | The filter's pose is fresh (`ekf` mode only) | `diagnostic_msgs/DiagnosticStatus` |
| `/scan` | `x 6.5, y 0.1, z −0.4, intensity 37` (one point) | About 1,300 such points per sweep, in the LiDAR frame | `sensor_msgs/PointCloud2` |
| `/obstacles` | `(6.2, −0.4) (6.9, −0.4) (6.9, 0.5) (6.2, 0.5)` | A box 6.2 m ahead, in `base_link`. An empty polygon means nothing ahead | `geometry_msgs/PolygonStamped` |
| `/goal_pose` | `x 120.0, y 45.0` | Drive to this point on the map. The orientation is ignored | `geometry_msgs/PoseStamped` |
| `/planned_path` | `(35.0, 12.0) → … → (120.0, 45.0)` | A list of points from the shuttle to the goal, in the `map` frame | `nav_msgs/Path` |
| `/to_can_bus` | `0x101  01 00 0A E2 07` | Forward gear, no brake, pedal 10, steering +5.18° | `can_msgs/Frame` |

Every node also reports its health on `/diagnostics`, and the controller's text telemetry on `/nav_telemetry` reads like `STATUS: NAVIGATING`, `Curr V: 2.50 m/s`. [[ROS Workspace Design]] explains the QoS choices behind these topics.

### 2.4 Packages

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/system-packages-dark.svg">
  <img alt="The ROS 2 packages in five layers, from the shared base to the launch" src="images/diagrams/system-packages-light.svg">
</picture>

<sub>Each outer box is a layer, and the boxes inside are packages. A package only uses packages in the layers to its left.</sub>

1. **Base.** [[nift_common]] is the single source of the shared facts: the vehicle's size and limits, the sensor mounts, the CAN protocol and the map origin. It has no nodes. The `maps/` folder holds the Lanelet2 map of the test track, `lanelet2_odr2024.osm`, which the shuttle and the simulation both use. It is converted from the public digital twin and shipped with its MIT notice.
2. **Autonomy.** [[nift_sensor]] for GNSS, localization and LiDAR, [[nift_waypoint]] for routing, and [[nift_control]] for the controller and the CAN encoding.
3. **Vehicle and sim.** [[shuttle_description]] is the robot model. Its URDF, run through `robot_state_publisher`, is the source of every static transform, such as `base_link → velodyne`. [[nift_carla]] holds the two simulators.
4. **Operator tools.** [[nift_rviz_plugins]] adds the operator panels to RViz. [[nift_web]] starts rosbridge, and `nift_web_frontend` is the browser dashboard that talks to it. Both are optional.
5. **Bringup.** [[nift_bringup]] starts the stack.

### 2.5 Starting the stack

One launch file starts everything: `system.launch.py` in [[nift_bringup]]. A **profile** names which components run, such as `shuttle` for full autonomy on the vehicle or `sim_kinematic` for full autonomy on a laptop. Rules reject a combination that can't work, and preflight checks test the CAN link, the GNSS server, the map and the disk before anything starts. Planning and control wait until `beacon_node` reports that the GNSS server accepted our key, so the shuttle can't move before it knows where it is. `web:=true` adds rosbridge for the dashboard. The [[launcher]] window does the same with clicks.

```bash
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic
```

[[Getting Started]] has the commands for each path.

### 2.6 Real vehicle and simulation share one code path

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/system-real-sim-dark.svg">
  <img alt="Real shuttle and simulation feed the same autonomy nodes" src="images/diagrams/system-real-sim-light.svg">
</picture>

The simulator replaces only what the hardware provides. It offers the same three interfaces as the shuttle. [[carla_bridge_node]] runs the shuttle in a CARLA world. Its Octane emulator speaks the same socket.io protocol, so `beacon_node` runs unchanged with a different server address. Its simulated LiDAR publishes the same `/scan` cloud in the same `velodyne` frame. Its virtual ECU reads the real CAN frames from `/to_can_bus` and decodes them with the protocol code in [[nift_common]].

[[kinematic_sim_node]] is the light backend, with no CARLA and no GPU. It shares the virtual ECU, the shuttle's speed model and the Octane emulator with the bridge, and moves the shuttle with a bicycle model. It has no LiDAR, so the `sim_kinematic` profile runs without perception and without the safety filter.

So the autonomy nodes never know whether they drive the shuttle or the simulator. Every simulated run also tests the CAN encoding and the GNSS client.

### 2.7 One source of truth for the vehicle

The vehicle's facts live in one YAML file, `vehicle.yaml` in [[nift_common]]. Python nodes read it through the frozen dataclass `ShuttleConfig`, and the URDF in [[shuttle_description]] loads the same file through xacro. So the wheelbase in the controller, the antenna mount in the TF tree and the vehicle in the simulator can't drift apart. [[ROS Workspace Design]] explains when a value is such a constant and when it is a ROS parameter.

## 3. References

- [ROS 2 Humble concepts](https://docs.ros.org/en/humble/Concepts.html): nodes, topics, TF and launch.
- B. Paden, M. Čáp, S. Z. Yong, D. Yershov and E. Frazzoli, "A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles," *IEEE Transactions on Intelligent Vehicles*, 2016.
