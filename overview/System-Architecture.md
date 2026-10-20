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

```mermaid
flowchart LR
    gnss(["GNSS beacons<br/>+ Octane server"]) -->|socket.io| beacon[beacon_node]
    lidarhw(["LiDAR driver"]) -->|"/scan"| lidar[lidar_node]
    beacon -->|"/gnss/fix<br/>/gnss/heading_deg"| tf[shuttle_tf_node]
    beacon -->|"/gnss/fix"| wp[waypoint_node]
    tf -->|"TF map → base_link"| wp
    rviz(["RViz"]) -->|"/goal_pose<br/>/initialpose"| wp
    web["web dashboard<br/>(rosbridge)"] -.->|"/goal_pose"| wp
    wp -.->|"/planned_path"| ctrl[trajectory_controller]
    beacon -.->|"/gnss/vel"| ctrl
    tf -.->|"TF map → base_link"| ctrl
    lidar -.->|"/obstacles"| ctrl
    ctrl -.->|"/nav_telemetry"| web
    ctrl -.-|uses| dbw[["dbw_interface<br/>(library)"]]
    ctrl -.->|"/to_can_bus"| can(["ros2_socketcan<br/>→ CAN bus → DBW ECU"])

    classDef later fill:#eeeeee,stroke:#999999,stroke-dasharray: 5 5,color:#555555
    class ctrl,web later
```

Square boxes are published nodes. Grey dashed boxes and dashed arrows are parts that aren't published yet. Rounded boxes are drivers, servers and tools from outside this repository (see [[External Dependencies]]). The box with double edges is a library, not a node.

Read the graph from left to right.

1. **Sensing.** [[beacon_node]] reads the front and rear GNSS beacons from the Octane server and publishes the position, the heading and the speed. [[lidar_node]] turns each LiDAR scan into 2D obstacle polygons on `/obstacles`.
2. **Localization.** [[shuttle_tf_node]] projects each GNSS fix into the flat `map` frame and broadcasts the shuttle's pose as the TF transform `map → base_link`. The controller reads the pose from TF. The planner projects the raw fix itself to find its start point.
3. **Planning.** [[waypoint_node]] waits for a goal from RViz or the dashboard. It routes on a Lanelet2 HD map from the shuttle to the goal, smooths the route and publishes `/planned_path`.
4. **Control.** `trajectory_controller` follows the path. It steers with Pure Pursuit, sets the speed with ADRC and slows down or stops for obstacles. It is not published yet.
5. **Actuation.** The controller hands its commands to [[dbw_interface]], the only code that knows the shuttle's CAN wire format. The resulting frames go out on `/to_can_bus`, and `ros2_socketcan` writes them to the CAN bus, where the drive-by-wire ECU moves the shuttle.

### Packages

```mermaid
flowchart TB
    bringup["nift_bringup<br/>ShuttleConfig"]
    sensor["nift_sensor<br/>beacon_node · lidar_node · shuttle_tf_node"]
    waypoint["nift_waypoint<br/>waypoint_node"]
    control["nift_control<br/>dbw_interface · trajectory_controller"]
    sim["nift_simulation<br/>vehicle model · CARLA bridge"]
    web["nift_web · nift_web_frontend<br/>dashboard"]
    waypoint -->|imports| bringup
    control -->|imports| bringup
    sim -.->|"decodes CAN with"| control
    classDef later fill:#eeeeee,stroke:#999999,stroke-dasharray: 5 5,color:#555555
    class sim,web later
```

The arrows are build and import dependencies, not topics. `nift_bringup` sits at the bottom, because it holds the vehicle constants that the other packages import.

| Package | Nodes | Status | Page |
|---|---|---|---|
| `nift_bringup` | none yet (vehicle constants) | constants published, system launch later | [[nift_bringup]] |
| `nift_sensor` | `beacon_node`, `lidar_node`, `shuttle_tf_node` | published | [[nift_sensor]] |
| `nift_waypoint` | `waypoint_node` | published | [[nift_waypoint]] |
| `nift_control` | `dbw_interface` (library), `trajectory_controller` | CAN interface published, controllers later | [[nift_control]] |
| `nift_simulation` | URDF vehicle model, RViz plugins, CARLA bridge | later | |
| `nift_web`, `nift_web_frontend` | rosbridge server and React dashboard | later | |

### Main topics

| Topic | Type | From | To |
|---|---|---|---|
| `/gnss/fix` | `sensor_msgs/NavSatFix` | `beacon_node` | `shuttle_tf_node`, `waypoint_node` |
| `/gnss/heading_deg` | `std_msgs/Float64` | `beacon_node` | `shuttle_tf_node` |
| `/gnss/vel` | `geometry_msgs/TwistStamped` | `beacon_node` | `trajectory_controller` |
| TF `map → base_link` | `tf2_msgs/TFMessage` | `shuttle_tf_node` | `waypoint_node`, `trajectory_controller` |
| `/scan` | `sensor_msgs/PointCloud2` | LiDAR driver or simulator | `lidar_node` |
| `/obstacles` | `geometry_msgs/PolygonStamped` | `lidar_node` | `trajectory_controller` |
| `/goal_pose` | `geometry_msgs/PoseStamped` | RViz or dashboard | `waypoint_node` |
| `/planned_path` | `nav_msgs/Path` | `waypoint_node` | `trajectory_controller` |
| `/to_can_bus` | `can_msgs/Frame` | `trajectory_controller` | `ros2_socketcan` or the simulator |
| `/nav_telemetry` | `std_msgs/String` | `trajectory_controller` | dashboard |

Every node also reports its health on `/diagnostics`. [[ROS Workspace Design]] explains the QoS choices behind these topics.

### Real vehicle and simulation share one code path

```mermaid
flowchart LR
    subgraph real["Real shuttle"]
        octane["Octane server<br/>+ 2 RTK beacons"]
        velo["LiDAR driver"]
        sock["ros2_socketcan<br/>→ DBW ECU"]
    end
    subgraph stack["Autonomy nodes (same code in both)"]
        beacon[beacon_node]
        lidar[lidar_node]
        ctrl["trajectory_controller<br/>+ dbw_interface"]
    end
    subgraph sim["CARLA simulation"]
        emu["Octane emulator"]
        clidar["simulated LiDAR"]
        vecu["virtual ECU<br/>(dbw_interface decoders)"]
    end
    octane -->|socket.io| beacon
    emu -.->|socket.io| beacon
    velo -->|"/scan"| lidar
    clidar -.->|"/scan"| lidar
    ctrl -->|"/to_can_bus"| sock
    ctrl -.->|"/to_can_bus"| vecu
    classDef later fill:#eeeeee,stroke:#999999,stroke-dasharray: 5 5,color:#555555
    class ctrl,emu,clidar,vecu later
```

The simulator replaces only what the hardware provides. On the left, the real shuttle feeds the stack through the Octane server, the LiDAR driver and the CAN bus. On the right, the CARLA bridge offers the same three interfaces. Its Octane emulator speaks the same socket.io protocol, so `beacon_node` runs unchanged with a different server address. Its simulated LiDAR publishes the same `/scan` cloud in the same `velodyne` frame. Its virtual ECU reads the real CAN frames from `/to_can_bus` and decodes them with the decoders in [[dbw_interface]].

So the nodes in the middle never know whether they drive the shuttle or the simulator. There is no simulation branch inside them, and every simulated run also tests the CAN encoding and the GNSS client. The CARLA bridge and the system launch that picks real or sim are published later.

### One source of truth for the vehicle

All vehicle constants live in one frozen dataclass, `ShuttleConfig`, in [[nift_bringup]]. Any node that needs the wheelbase or the steering limit imports it from there. [[ROS Workspace Design]] explains when a value is a constant there and when it is a ROS parameter.

## References

- [ROS 2 Humble concepts](https://docs.ros.org/en/humble/Concepts.html): nodes, topics, TF and launch.
- B. Paden, M. Čáp, S. Z. Yong, D. Yershov and E. Frazzoli, "A Survey of Motion Planning and Control Techniques for Self-Driving Urban Vehicles," *IEEE Transactions on Intelligent Vehicles*, 2016.
