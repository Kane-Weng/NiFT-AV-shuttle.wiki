# System Architecture

> How the NiFT shuttle stack is split into layers, and how data flows from the sensors to the CAN bus. Code: [repository root](https://github.com/Kane-Weng/NiFT-AV-shuttle).

## Functionality

The shuttle has to turn raw sensor data into steering, throttle and brake commands many times per second. The stack splits this job into four layers. Each layer is a ROS 2 package with a small, typed interface. So each part can be tested on its own. The simulator can also replace the hardware without touching the autonomy code.

## Concepts

<details>
<summary><b>Nodes and topics</b></summary>

A ROS 2 node is a program that does one job. Nodes exchange typed messages over named topics. One node publishes to a topic, and any number of nodes can subscribe to it.

</details>

<details>
<summary><b>The classic AV pipeline</b></summary>

Most autonomy stacks follow the same order. Sensing and localization work out where the vehicle is and what is around it. Planning picks a path. Control follows that path. Actuation turns the commands into motion.

</details>

<details>
<summary><b>TF</b></summary>

ROS keeps a tree of coordinate frames. A node publishes the transform between two frames, and any other node can look it up. The shuttle's pose is the transform from `map` to `base_link`.

</details>

<details>
<summary><b>Hardware boundary</b></summary>

A simulator is most useful when it replaces only the hardware. Then the code tested in simulation is the code that drives the real vehicle.

</details>

## Design

### Layers and data flow

```mermaid
flowchart LR
    octane["Octane server<br/>(GNSS RTK beacons)"] -->|socket.io| beacon[beacon_node]
    beacon -->|"/gnss/fix, /gnss/heading_deg"| tf[shuttle_tf_node]
    beacon -->|/gnss/fix| wp[waypoint_node]
    beacon -->|/gnss/vel| ctrl[trajectory_controller]
    tf -->|"TF map → base_link"| ctrl
    lidar[LiDAR] -->|point cloud| lnode[lidar_node]
    lnode -->|/obstacles| ctrl
    ui["RViz or web dashboard"] -->|/goal_pose| wp
    wp -->|/planned_path| ctrl
    ctrl -->|/to_can_bus| ecu["SocketCAN to the<br/>drive-by-wire ECU"]
```

| Layer | Package | Main nodes | What it does |
|---|---|---|---|
| Sensing and localization | `nift_sensor` | `beacon_node`, `shuttle_tf_node`, `lidar_node` | Reads the GNSS RTK beacons and publishes position, heading and speed. Broadcasts the `map → base_link` transform. Turns the LiDAR point cloud into obstacle polygons. |
| Planning | `nift_waypoint` | `waypoint_node` | Plans a route on the Lanelet2 HD map from the current position to the goal, and smooths it into a path. |
| Control | `nift_control` | `trajectory_controller` | Follows the path with Pure Pursuit for steering and ADRC for speed. Safety filters slow down or stop for obstacles. Encodes the result into CAN frames. |
| Actuation | `ros2_socketcan` | `socket_can_sender`, `socket_can_receiver` | Bridges the `/to_can_bus` topic to the shuttle's CAN bus and its drive-by-wire ECU. |

Two more packages sit beside the pipeline. `nift_simulation` holds the vehicle model and the CARLA simulation. `nift_web` and `nift_web_frontend` serve a live dashboard that reads and writes ROS topics through rosbridge.

### Main topics

| Topic | Type | From | To |
|---|---|---|---|
| `/gnss/fix` | `sensor_msgs/NavSatFix` | `beacon_node` | `shuttle_tf_node`, `waypoint_node` |
| `/gnss/heading_deg` | `std_msgs/Float64` | `beacon_node` | `shuttle_tf_node` |
| `/gnss/vel` | `geometry_msgs/TwistStamped` | `beacon_node` | `trajectory_controller` |
| `/obstacles` | `geometry_msgs/PolygonStamped` | `lidar_node` | `trajectory_controller` |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz or dashboard | `waypoint_node` |
| `/planned_path` | `nav_msgs/Path` | `waypoint_node` | `trajectory_controller` |
| `/to_can_bus` | `can_msgs/Frame` | `trajectory_controller` | `ros2_socketcan` |
| `/nav_telemetry` | `std_msgs/String` | `trajectory_controller` | dashboard |

### One source of truth for the vehicle

All vehicle constants live in one frozen dataclass, [`ShuttleConfig`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/shuttle_config.py). The controllers, the safety filters and the simulator all import it. A change to the wheelbase or the steering limit happens in one place and reaches every node. Because the dataclass is frozen, no node can change a constant by accident at runtime.

The same file defines `VehicleState`, the pose and speed that the controller updates every cycle. The controller reads the pose from the `map → base_link` transform. It also keeps the rear axle position, because Pure Pursuit steers from the rear axle.

### Real vehicle and simulation share one code path

The controller always produces real CAN frames, also in simulation. In CARLA, a virtual ECU inside the simulation bridge decodes those frames into vehicle commands. So the CAN encoding is tested in every simulated run. The GNSS input works the same way. The bridge also runs an emulator of the Octane server, so `beacon_node` connects to it exactly as it connects to the real server.

## References

- [ROS 2 Humble concepts](https://docs.ros.org/en/humble/Concepts.html): nodes, topics, TF and launch.
- B. Paden, M. Čáp, S. Z. Yong, D. Yershov and E. Frazzoli, "A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles," *IEEE Transactions on Intelligent Vehicles*, 2016.
