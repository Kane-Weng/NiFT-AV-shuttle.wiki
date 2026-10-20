# shuttle_tf_node

> Turns each GNSS fix and heading into the `map → base_link` transform, the shuttle's pose on the map. Package: [[nift_sensor]]. Code: [`nift_sensor/shuttle_tf_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py)

## Functionality

The planner draws its route on a flat map in metres, and the controller needs to know where the shuttle is on that map. GNSS gives something else, the latitude and longitude of an antenna on the roof, plus a compass heading. `shuttle_tf_node` bridges the two. On every fix it projects the antenna's position onto the map, moves it back from the antenna to the shuttle's reference point, and publishes the result as the `map → base_link` transform. Every other node then asks TF2 where the shuttle is.

Frames, TF2, UTM and the heading conventions are explained in [[Coordinate Frames and TF2]]. This page covers how the node uses them.

## Interfaces

```mermaid
flowchart LR
    beacon["beacon_node"] -->|"/gnss/fix"| node["shuttle_tf_node"]
    beacon -->|"/gnss/heading_deg"| node
    node -->|"/tf<br/>map → base_link"| wp["waypoint_node"]
    node -->|"/tf<br/>map → base_link"| ctrl["trajectory_controller"]
    node -->|"/tf<br/>map → base_link"| rviz["RViz"]
    node -.->|"/diagnostics"| diag["diagnostics"]
```

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `/gnss/fix` | `sensor_msgs/NavSatFix` | 50 Hz | Front antenna position. Each fix triggers one transform |
| in | `/gnss/heading_deg` | `std_msgs/Float64` | 50 Hz | Compass heading, 0° = north, clockwise. The latest value is kept |
| out | `/tf` `map → base_link` | `geometry_msgs/TransformStamped` | one per fix | The shuttle's pose on the map, with the fix's timestamp |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Health under the name `TF Bridge` |

Both subscriptions use the sensor data QoS profile, to match `beacon_node` ([L72-L75](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L72-L75)).

## Design

### The tree

```mermaid
flowchart TD
    map["map"] -->|"shuttle_tf_node<br/>(dynamic, from GNSS)"| base["base_link"]
    base -->|"robot_state_publisher<br/>(static, from the URDF)"| chassis["chassis"]
    base --> foot["base_footprint<br/>(on the ground, 0.9525 m below)"]
    chassis --> velodyne["velodyne<br/>(LiDAR, tilted 15° down)"]
    chassis --> gps1["gps_frame_1<br/>(front antenna)"]
    chassis --> gps2["gps_frame_2<br/>(rear antenna)"]
    chassis --> wheels["wheel and steering frames"]
    base -.->|"shuttle_tf.launch.py<br/>(static, placeholder)"| lidar["lidar_link"]
```

- `map` is a flat frame in metres, with its origin at a fixed point at Mcity and its axes pointing east and north.
- `base_link` is the shuttle's reference point, the midpoint between the front and rear axles. Its x axis points forward.
- The sensor frames come from the shuttle's URDF, which `robot_state_publisher` publishes as static transforms. The vehicle model is published later with `shuttle_description`. These frames never depend on localization. [[lidar_node]] relies on that to correct the LiDAR's tilt.
- `lidar_link` comes from `shuttle_tf.launch.py` (see [Running and testing](#running-and-testing)). Its numbers are placeholders, and `lidar_node` uses `velodyne` by default, not `lidar_link`.

The shuttle has no wheel odometry, on the vehicle or in CARLA, so the tree has no `odom` frame. Nothing else publishes a parent of `base_link`, so `shuttle_tf_node` can publish `map → base_link` directly.

> [!NOTE]
> If a source of wheel odometry is added later, it will publish `odom → base_link`. `shuttle_tf_node` would then have to publish `map → odom` instead, as REP 105 describes, so that `base_link` keeps a single parent. See [[Coordinate Frames and TF2]].

### From a GNSS fix to a transform

```mermaid
flowchart TD
    head["/gnss/heading_deg<br/>compass h"] --> yaw["heading_callback<br/>ψ = 90° − h, in radians"]
    yaw --> store[("current_yaw_enu")]
    fix["/gnss/fix<br/>lat, lon"] --> proj["1 Project<br/>UtmProjector → UTM metres"]
    proj --> sub["Subtract the origin's UTM<br/>→ antenna (x_a, y_a) in map"]
    sub --> off["3 Move back to base_link<br/>subtract the rotated antenna offset"]
    store --> off
    off --> tf["4 Publish map → base_link<br/>(x_b, y_b, 0), yaw-only quaternion,<br/>stamp of the fix"]
```

The node keeps the latest heading ([`heading_callback`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L96-L98)), and on every fix it runs four steps ([`gps_fix_callback`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L100-L129)).

1. **Project.** Lanelet2's `UtmProjector` converts the fix's latitude and longitude into UTM metres. The node subtracts the UTM position of the map origin, which it computes once at startup ([L56-L64](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L56-L64)). The result is the front antenna's position $(x_a, y_a)$ in `map`.
2. **Convert the heading.** The compass heading $h$ becomes an ENU yaw, $\psi = 90^\circ - h$, in radians. This happens in the heading callback, so step 3 uses the newest heading.
3. **Move back to `base_link`.** The fix is the antenna's position, not `base_link`'s. The node subtracts the antenna's offset $(o_x, o_y)$, measured in the vehicle frame and rotated into the map by the yaw.
4. **Publish** the `map → base_link` transform, with translation $(x_b, y_b, 0)$, a yaw-only quaternion, and the fix's timestamp.

Step 3 in full is

$$
\begin{bmatrix} x_b \\ y_b \end{bmatrix} = \begin{bmatrix} x_a \\ y_a \end{bmatrix} - \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} o_x \\ o_y \end{bmatrix}
$$

```mermaid
flowchart LR
    rear(("rear<br/>antenna")) --- base(("base_link<br/>mid-wheelbase")) ---|"o_x ≈ 1.04 m"| front(("front<br/>antenna<br/>= /gnss/fix"))
```

The front antenna sits about 1.04 m ahead of `base_link` on the centre line. Skipping this step would put the shuttle's reference point a metre ahead of where it really is, in whichever direction the shuttle faces.

> [!IMPORTANT]
> `waypoint_node` projects GNSS fixes with the same UTM projector and the same map origin. If the two nodes used different origins, the route and the shuttle's pose would be shifted against each other, and the controller would chase a path that isn't there.

> [!NOTE]
> The heading is measured against true north, but the map's y axis is UTM grid north. At Mcity the two differ by about 1.8° (grid convergence, see [[Coordinate Frames and TF2]]). The node doesn't correct for it, so the published yaw carries that offset.

## Configuration

```mermaid
flowchart LR
    org["map_origin_lat<br/>map_origin_lon"] -.-> proj["1 Project and<br/>subtract origin"]
    off["gnss.offset_x<br/>gnss.offset_y"] -.-> lever["3 Move back<br/>to base_link"]
    proj --> lever --> pub["4 Publish"]
```

The map origin acts on the projection in step 1. The antenna offset acts on step 3. Parameters are read once at startup ([L46-L54](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L46-L54)).

| Group | Parameter | Code default | `shuttle_tf.yaml` | Meaning |
|---|---|---|---|---|
| Map origin | `map_origin_lat` | 42.3005 | 42.3005 | Latitude of the `map` origin, near Mcity |
| | `map_origin_lon` | −83.6987 | −83.6987 | Longitude of the `map` origin |
| Antenna offset | `gnss.offset_x` | 1.041 m | 1.3 m | How far the front antenna sits ahead of `base_link` |
| | `gnss.offset_y` | 0.0 m | 0.0 m | How far the front antenna sits to the left of `base_link` |

> [!WARNING]
> **Which antenna offset applies is still open.** [`config/shuttle_tf.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/shuttle_tf.yaml) sets `gnss.offset_x: 1.3` under the node name `shuttle_dynamic_broadcaster`, but [`launch/shuttle_tf.launch.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/launch/shuttle_tf.launch.py#L31-L36) starts the node as `shuttle_tf_broadcaster`. So the file does not apply through that launch, and the code default of 1.041 m is used. The URDF puts the antennas at ±1.04 m. Which value matches the shuttle has to be decided before either is changed.

## Failure modes and health

```mermaid
stateDiagram-v2
    state "WARN<br/>Waiting for initial /gnss/fix" as Waiting
    state "OK<br/>Publishing map → base_link" as OK
    state "ERROR<br/>GNSS STALE" as Stale
    [*] --> Waiting
    Waiting --> OK: first fix
    OK --> Stale: no fix for 2 s
    Stale --> OK: fix arrives
```

The node reports its health through ROS diagnostics under the name `TF Bridge`, with hardware ID `tf_broadcaster` ([L82-L94](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L82-L94)). It warns while it waits for the first fix. It reports an error, `GNSS STALE`, when no fix has arrived for more than 2 seconds. Because `beacon_node` goes silent instead of repeating old positions, a GNSS outage shows up here too (see [[beacon_node]]).

| Problem | What the node does | What you see |
|---|---|---|
| No fixes yet | Publishes nothing | Diagnostics WARN. Lookups of `map → base_link` fail |
| Fixes stop | Stops publishing | Diagnostics ERROR after 2 s. TF keeps the last transform |
| Fix before the first heading | Uses yaw 0 (facing east) | The very first transform faces east, with the offset in the wrong direction. `beacon_node` publishes the fix just before the heading, so this happens once |
| Wrong `gnss.offset_x` | Moves the pose by the error, along the heading | The shuttle appears shifted forward or back on the map |
| Different map origin than `waypoint_node` | Nothing detects it | Route and pose don't line up |

> [!WARNING]
> TF2 keeps the last `map → base_link` after the fixes stop. A lookup at time zero still returns it. Nodes that drive the shuttle must watch the GNSS topics or the transform's stamp, not just whether the lookup succeeds.

The transform carries the fix's timestamp, which is Octane's time for the front beacon. Lookups at time zero, which `lidar_node` and `waypoint_node` use, don't depend on it.

## Running and testing

`shuttle_tf.launch.py` starts two nodes.

```mermaid
flowchart LR
    launch["shuttle_tf.launch.py"] --> n1["shuttle_tf_node<br/>name shuttle_tf_broadcaster<br/>+ shuttle_tf.yaml"]
    launch --> n2["static_transform_publisher<br/>base_link → lidar_link<br/>x 1.53, z 0.96, pitch 0.2618"]
```

The static transform ([L43-L52](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/launch/shuttle_tf.launch.py#L43-L52)) is marked in the code as a placeholder until the LiDAR mount is measured. Its pitch of 0.2618 rad is the 15° tilt.

```bash
ros2 launch nift_sensor shuttle_tf.launch.py
ros2 run tf2_ros tf2_echo map base_link      # the pose should follow the shuttle
ros2 run tf2_tools view_frames               # draws the tree into frames.pdf
```

In RViz, set the fixed frame to `map` and add the TF display. The `base_link` axes should sit between the axles, with x pointing the way the shuttle faces. The package tests are linters only (flake8, pep257, copyright).

## Background

- [[Coordinate Frames and TF2]] covers frames and transforms, REP 103 and 105, the TF2 tree, quaternions, UTM, grid convergence and compass versus ENU yaw.
- [[GNSS RTK]] explains where the fix and the two-antenna heading come from.
