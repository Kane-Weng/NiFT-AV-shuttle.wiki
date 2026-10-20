# System Architecture

> How the NiFT shuttle stack is split into ROS 2 packages and nodes, and how data flows from the sensors to the CAN bus. Code: [repository root](https://github.com/Kane-Weng/NiFT-AV-shuttle)

## Functionality

The shuttle has to turn raw sensor data into gear, brake, throttle and steering commands many times per second. The stack splits this job into small ROS 2 nodes. Each node does one job and talks to the others over typed topics. So each part can be tested on its own, and a simulator can replace the hardware without touching the autonomy code.

The repository is being published package by package. This page shows the whole stack, and marks the parts that aren't published yet.

<details>
<summary><b>New to ROS 2?</b></summary>

A node is a program that does one job. Nodes exchange typed messages over named topics. One node publishes to a topic, and any number of nodes can subscribe to it. Most autonomy stacks follow the same order. Sensing and localization work out where the vehicle is and what is around it. Planning picks a path. Control follows that path. Actuation turns the commands into motion. [[ROS Workspace Design]] explains how our packages, parameters and topics are organized.

</details>

## Design

### The node graph

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/system-node-graph-dark.svg">
  <img alt="Node graph in four stages: sensing and localization, planning, control, actuation" src="images/diagrams/system-node-graph-light.svg">
</picture>

Read the graph from left to right. Each numbered stage is one step from the sensors to the wheels. Grey boxes are parts that aren't published yet. [[Reading the Diagrams]] explains every shape and arrow.

1. **Sensing and localization.** [[beacon_node]] reads the front and rear GNSS beacons from the Octane server and publishes the position, the heading and the speed. [[shuttle_tf_node]] projects each GNSS fix into the flat `map` frame and broadcasts the shuttle's pose as the TF transform `map → base_link`. [[lidar_node]] turns each LiDAR scan into 2D obstacle polygons on `/obstacles`.
2. **Planning.** [[waypoint_node]] waits for a goal from the operator, in RViz or on the web dashboard. It routes on a Lanelet2 HD map from the shuttle to the goal, smooths the route and publishes `/planned_path`.
3. **Control.** `trajectory_controller` follows the path. It steers with Pure Pursuit, sets the speed with ADRC and slows down or stops for obstacles. It reads the speed, the obstacles and the pose straight from stage 1, on the arrow above the stages. It also sends its state to the web dashboard on `/nav_telemetry`, which is feedback and so isn't drawn. It is not published yet.
4. **Actuation.** The controller hands its commands to [[dbw_interface]], the only code that knows the shuttle's CAN wire format. The frames go out on `/to_can_bus`, and `ros2_socketcan` writes them to the CAN bus, where the drive-by-wire ECU moves the shuttle.

### Main topics

The graph shows who sends what to whom. This table shows what one message looks like. The examples tell one small story. The shuttle is 34 m east and 12 m north of the map origin, facing east at 2.5 m/s, with a box 6 m ahead, on its way to a goal.

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/gnss/fix` | `lat 42.30061, lon −83.69827` | The front antenna's position on Earth, in degrees | `sensor_msgs/NavSatFix` |
| `/gnss/heading_deg` | `90.0` | Facing east (0 is north, clockwise) | `std_msgs/Float64` |
| `/gnss/vel` | `twist.linear.x: 2.5` | Driving at 2.5 m/s, about 9 km/h | `geometry_msgs/TwistStamped` |
| TF `map → base_link` | `x 34.0, y 12.0, yaw 0°` | The shuttle's pose in metres on the flat map, facing +x (east) | `tf2_msgs/TFMessage` |
| `/scan` | `x 6.5, y 0.1, z −0.4, intensity 37` (one point) | Tens of thousands of such points per scan, in the LiDAR frame | `sensor_msgs/PointCloud2` |
| `/obstacles` | `(6.2, −0.4) (6.9, −0.4) (6.9, 0.5) (6.2, 0.5)` | A box 6.2 m ahead, slightly to the left. An empty polygon means nothing ahead | `geometry_msgs/PolygonStamped` |
| `/goal_pose` | `x 120.0, y 45.0` | Drive to this point on the map. The orientation is ignored | `geometry_msgs/PoseStamped` |
| `/planned_path` | `(34.0, 12.0) → … → (120.0, 45.0)` | A list of points from the shuttle to the goal, in the `map` frame | `nav_msgs/Path` |
| `/to_can_bus` | `0x101  01 00 0A E2 07` | Forward gear, no brake, pedal 10, steering +5.18° | `can_msgs/Frame` |
| `/nav_telemetry` | JSON text | The controller's state for the dashboard (published later) | `std_msgs/String` |

Every node also reports its health on `/diagnostics`. [[ROS Workspace Design]] explains the QoS choices behind these topics.

### Packages

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/system-packages-dark.svg">
  <img alt="The ROS 2 packages and their nodes" src="images/diagrams/system-packages-light.svg">
</picture>

Each outer box is a ROS 2 package, and the boxes inside it are its nodes. `dbw_interface` is a library, not a node. `ShuttleConfig` holds the vehicle constants, which `nift_waypoint` and `nift_control` import. The packages in grey aren't published yet.

| Package | Status | Page |
|---|---|---|
| `nift_bringup` | constants published, system launch later | [[nift_bringup]] |
| `nift_sensor` | published | [[nift_sensor]] |
| `nift_waypoint` | published | [[nift_waypoint]] |
| `nift_control` | CAN interface published, controllers later | [[nift_control]] |
| `nift_simulation` | later (vehicle model, RViz plugins, CARLA bridge) | |
| `nift_web`, `nift_web_frontend` | later (rosbridge server and React dashboard) | |

### Real vehicle and simulation share one code path

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/system-real-sim-dark.svg">
  <img alt="Real shuttle and CARLA simulation feed the same autonomy nodes" src="images/diagrams/system-real-sim-light.svg">
</picture>

Orange boxes with a thick outline exist only on the real shuttle. Blue dashed boxes exist only in the CARLA simulation. Everything else is the same code in both.

The simulator replaces only what the hardware provides. The CARLA bridge offers the same three interfaces as the shuttle. Its Octane emulator speaks the same socket.io protocol, so `beacon_node` runs unchanged with a different server address. Its simulated LiDAR publishes the same `/scan` cloud in the same `velodyne` frame. Its virtual ECU reads the real CAN frames from `/to_can_bus` and decodes them with the decoders in [[dbw_interface]].

So the autonomy nodes never know whether they drive the shuttle or the simulator. There is no simulation branch inside them, and every simulated run also tests the CAN encoding and the GNSS client. The CARLA bridge and the system launch that picks real or sim are published later.

### One source of truth for the vehicle

All vehicle constants live in one frozen dataclass, `ShuttleConfig`, in [[nift_bringup]]. Any node that needs the wheelbase or the steering limit imports it from there. [[ROS Workspace Design]] explains when a value is a constant there and when it is a ROS parameter.

## References

- [ROS 2 Humble concepts](https://docs.ros.org/en/humble/Concepts.html): nodes, topics, TF and launch.
- B. Paden, M. Čáp, S. Z. Yong, D. Yershov and E. Frazzoli, "A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles," *IEEE Transactions on Intelligent Vehicles*, 2016.
