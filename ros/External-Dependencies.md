# External Dependencies

> The drivers, servers and libraries that the stack relies on but doesn't contain. Where each one plugs into our nodes, and where it comes from.

## Functionality

Our packages cover the autonomy logic, from a GNSS fix to a CAN frame. Everything at the edges comes from outside. A driver turns the LiDAR's packets into a ROS point cloud, a server reports the GNSS beacons, and a bridge writes our CAN frames to the bus. None of them has a package in this repository, but the stack can't drive without them. This page lists each one, says which node it feeds, and how to get it.

## Design

### Where they plug in

```mermaid
flowchart LR
    beacons(["2 RTK GNSS beacons"]) -->|"RTK positions"| octane(["Octane server"])
    octane -->|"socket.io"| beacon[beacon_node]
    lidarhw(["LiDAR + driver"]) -->|"/scan"| lidar[lidar_node]
    cam(["camera driver"])
    l2(["Lanelet2<br/>(apt)"]) -.-|"imported by"| tf[shuttle_tf_node]
    l2 -.-|"imported by"| wp[waypoint_node]
    ctrl[trajectory_controller] -->|"/to_can_bus"| sock(["ros2_socketcan<br/>(apt)"])
    sock -->|"SocketCAN can0"| ecu(["drive-by-wire ECU"])

    classDef later fill:#eeeeee,stroke:#999999,stroke-dasharray: 5 5,color:#555555
    class ctrl later
```

Rounded boxes are external. Square boxes are our nodes, and the grey dashed one isn't published yet. Solid arrows carry data, and dotted lines mean a library is imported. The camera driver has no arrow, because no published node uses images yet.

Read the diagram from the edges inward.

1. **GNSS.** Two RTK beacons on the shuttle report their positions to Mcity's Octane server. [[beacon_node]] connects to Octane as a socket.io client and turns the reports into `/gnss/*` topics.
2. **LiDAR.** A driver publishes each scan as a `sensor_msgs/PointCloud2` on `/scan`, in the `velodyne` frame. [[lidar_node]] turns it into obstacles.
3. **Lanelet2.** [[shuttle_tf_node]] uses Lanelet2's UTM projector to turn latitude and longitude into map coordinates. [[waypoint_node]] uses it to load the HD map and route on it.
4. **CAN.** The trajectory controller publishes `can_msgs/Frame` messages built by [[dbw_interface]]. `ros2_socketcan` writes them to the CAN bus, where the drive-by-wire ECU acts on them.

### The dependencies

| Dependency | Plugs into | Source | Status in this repo |
|---|---|---|---|
| `ros2_socketcan` | `/to_can_bus` from the trajectory controller | apt, `ros-humble-ros2-socketcan` | used as is, never copied in. Started by the system launch, which is published later |
| `can_msgs` | message type of `/to_can_bus` | apt, through rosdep | declared in `nift_control/package.xml` |
| LiDAR driver | `/scan` into `lidar_node` | to be written | not part of the repo |
| Camera driver | none yet | to be written | not part of the repo |
| GNSS beacons and Octane | socket.io into `beacon_node` | Mcity infrastructure | the client is `beacon_node`. Settings come from `.env` |
| `python-socketio`, `python-dotenv` | inside `beacon_node` | pip, `nift_sensor/requirements.txt` | installed by CI |
| Lanelet2 | inside `shuttle_tf_node` and `waypoint_node` | apt, through rosdep (`lanelet2`) | declared in both `package.xml` files |
| Lanelet2 example maps | demo map for `waypoint_node` | apt, `ros-humble-lanelet2-maps` | used in the [[Getting Started]] demo |
| Open3D, scikit-learn, SciPy, NumPy | inside `lidar_node` | apt, through rosdep | declared in `nift_sensor/package.xml` |

### ros2_socketcan

`ros2_socketcan` from the Autoware Foundation bridges ROS 2 topics and Linux SocketCAN. Its sender node subscribes to `to_can_bus` and writes each frame to `can0`, and its receiver node publishes incoming frames on `from_can_bus`. Both are lifecycle nodes. We install it from apt and keep its defaults. [[SocketCAN]] explains the bridge, the interface setup and how to test it with virtual CAN interfaces.

> [!NOTE]
> No published package depends on `ros2_socketcan` yet, because only the system launch starts it. Install it by hand to try the bridge before then: `sudo apt install ros-humble-ros2-socketcan`.

### LiDAR driver

*To be written.* What the stack expects from the driver is already fixed by `lidar_node`.

- A `sensor_msgs/PointCloud2` with x, y and z fields on `/scan`. The topic is the `input_topic` parameter of `lidar_node`.
- The cloud's frame is `velodyne`, set by the `lidar_frame` parameter. A TF transform from `base_link` to that frame must exist, because `lidar_node` uses it to correct the sensor's tilt.

<!-- Kane: sensor model, driver package and version, network setup, launch arguments, scan rate, mounting and the base_link -> velodyne transform. -->

### Camera driver

*To be written.* No published node subscribes to camera images yet.

<!-- Kane: camera model, driver package, topics and frames, what the images are used for. -->

### GNSS beacons and the Octane server

The shuttle carries two RTK GNSS beacons, one at the front and one at the rear. Mcity's Octane server tracks them and streams their positions over socket.io. `beacon_node` logs in with an API key, joins the beacon channel and keeps only the two beacon IDs from its settings. The connection settings come from environment variables, usually in `nift_sensor/.env`. [[GNSS RTK]] explains RTK, Octane and socket.io, and [[beacon_node]] explains the node.

*To be written:* the beacon hardware and how it reaches the server.

<!-- Kane: receiver model, antennas, correction source, update rate, how the beacons report to Octane. -->

> [!NOTE]
> Without Octane access, `beacon_node` can't run. The CARLA simulation brings an Octane emulator that speaks the same protocol. It is published later.

### Lanelet2

Lanelet2 is a C++ library for HD maps with Python bindings, installed from apt as part of ROS Humble. The stack uses three parts of it.

- `lanelet2.projection.UtmProjector` turns latitude and longitude into metres around a map origin. `shuttle_tf_node` and `waypoint_node` each create one. They must be given the same origin, or their `map` frames won't line up.
- `lanelet2.io` loads the `.osm` map.
- `lanelet2.routing` and `lanelet2.traffic_rules` build the routing graph and find the shortest route.

The map of the Mcity test track isn't published. Lanelet2's own example map from `ros-humble-lanelet2-maps` works for trying the planner. See [[Lanelet2 Routing]] for how routing works.

## References

- [ros2_socketcan](https://github.com/autowarefoundation/ros2_socketcan)
- [Lanelet2](https://github.com/fzi-forschungszentrum-informatik/Lanelet2)
- [python-socketio](https://python-socketio.readthedocs.io/)
