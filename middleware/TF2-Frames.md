# TF2 Frames

> How the stack keeps track of where every coordinate frame is, and how a GNSS fix becomes the shuttle's pose on the map. Layer: Middleware. Code: [`nift_sensor/shuttle_tf_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/shuttle_tf_node.py)

## Functionality

Every part of the shuttle sees the world from its own point of view. The LiDAR reports an obstacle 5 m in front of the LiDAR. The GNSS beacon reports a position in latitude and longitude. The planner draws its route on a fixed, flat map, and the controller needs to know where the shuttle is on that map. Before any of these pieces can work together, their numbers have to be converted into a common frame.

TF2 is the ROS 2 library that does this. It keeps every transform between frames in one shared tree, so any node can ask where frame A is relative to frame B, at a given time. On the shuttle, `shuttle_tf_node` adds the most important transform, `map → base_link`, computed from GNSS. The vehicle model adds the fixed transforms from `base_link` to each sensor.

## Concepts

<details>
<summary><b>Coordinate frames and transforms</b></summary>

A coordinate frame is an origin plus three perpendicular axes. A position only means something together with the frame it is measured in.

A transform between two frames is a rotation $R$ and a translation $\mathbf{t}$. The transform from frame $A$ to frame $B$, written $T_{AB}$, describes where $B$ sits inside $A$. It converts a point measured in $B$ into the same point measured in $A$.

$$
\mathbf{p}_A = R_{AB}\,\mathbf{p}_B + \mathbf{t}_{AB}
$$

It is handy to pack both parts into one 4×4 homogeneous matrix. A point then gets a fourth coordinate equal to 1, and a transform becomes a single matrix product.

$$
T_{AB} = \begin{bmatrix} R_{AB} & \mathbf{t}_{AB} \\ \mathbf{0}^\top & 1 \end{bmatrix}
$$

Two rules make transforms easy to combine.

- **Chaining:** to go from $C$ to $A$ through $B$, multiply the transforms, $T_{AC} = T_{AB}\,T_{BC}$.
- **Inverting:** to go the other way, invert the transform, $T_{BA} = T_{AB}^{-1}$. For a rigid transform the inverse is cheap, with rotation $R^\top$ and translation $-R^\top\mathbf{t}$.

ROS writes a transform as `parent → child`, for example `map → base_link`. It gives the pose of the child frame inside the parent frame.

</details>

<details>
<summary><b>ROS frame conventions</b></summary>

Two ROS standards, called REPs, fix the conventions so that packages from different authors fit together.

[REP 103](https://www.ros.org/reps/rep-0103.html) sets the units and axes. Distances are in metres and angles in radians. Frames are right-handed. On a vehicle, x points forward, y points left and z points up. For a frame fixed to the world, x points east, y north and z up, which is called ENU (east, north, up).

[REP 105](https://www.ros.org/reps/rep-0105.html) names the main frames of a mobile robot and what each one promises.

| Frame | Fixed to | Promise |
|---|---|---|
| `map` | The world | Global and accurate over the long term, but the robot's pose in it can jump when a new correction arrives |
| `odom` | The world | Smooth and continuous with no jumps, but it drifts slowly over time |
| `base_link` | The robot | Moves with the robot |

The usual chain is `map → odom → base_link`. Wheel odometry provides the smooth `odom → base_link`. A localization system such as GNSS provides `map → odom`, which absorbs the drift. A robot without odometry can skip `odom` and publish `map → base_link` directly.

</details>

<details>
<summary><b>The TF2 tree</b></summary>

TF2 stores all frames in a tree. Every frame has exactly one parent, except the root, and there are no loops. Because the tree has a single path between any two frames, TF2 can always find the transform between them by chaining and inverting along that path.

Transforms come in two kinds.

- **Static transforms** never change, like a sensor bolted to the chassis. They are published once on `/tf_static`, and late subscribers still receive them.
- **Dynamic transforms** change over time, like the shuttle moving on the map. They are published again and again on `/tf`, each with a timestamp.

A node publishes transforms with a broadcaster. A node that needs transforms creates a buffer and a listener. The listener subscribes to `/tf` and `/tf_static` and fills the buffer, which keeps a few seconds of history. The node then calls `lookup_transform(target, source, time)`. Asking for time zero means "the latest available". Asking for a specific time lets TF2 interpolate between stored transforms, so a LiDAR scan can be transformed with the pose from the moment it was taken. Asking for a time outside the stored history raises an error instead of guessing.

A few tools help when the tree doesn't look right.

```bash
ros2 run tf2_tools view_frames             # draw the whole tree into frames.pdf
ros2 run tf2_ros tf2_echo map base_link    # print one transform as it updates
```

In RViz, the TF display shows every frame as a set of axes.

</details>

<details>
<summary><b>Quaternions</b></summary>

ROS stores rotations as quaternions, four numbers $(x, y, z, w)$ with $x^2 + y^2 + z^2 + w^2 = 1$. Three angles such as roll, pitch and yaw are easier to read, but they have a singularity. When the pitch reaches 90°, roll and yaw describe the same motion and one degree of freedom is lost, which is called gimbal lock. Quaternions have no such point, they combine with a simple product, and they interpolate smoothly between two orientations.

A ground vehicle mostly turns about the vertical axis. A pure yaw $\psi$ about z has a simple quaternion.

$$
q = \left(0,\ 0,\ \sin\tfrac{\psi}{2},\ \cos\tfrac{\psi}{2}\right)
$$

Getting the yaw back from any quaternion uses this formula.

$$
\psi = \operatorname{atan2}\!\left(2(wz + xy),\ 1 - 2(y^2 + z^2)\right)
$$

`shuttle_tf_node` uses both, the first to publish its transform and the second to read the simulator's odometry.

</details>

<details>
<summary><b>Map projections and UTM</b></summary>

Latitude and longitude are angles on a curved Earth (see [[GNSS RTK and Octane]]). A planner and a controller want flat x and y coordinates in metres. A map projection converts one into the other. No projection keeps every distance and angle exactly, but over a small area the errors can be made tiny.

UTM (Universal Transverse Mercator) splits the world into 60 zones, each 6° of longitude wide, and projects each zone onto its own flat grid. Inside a zone, distances are within about 0.1% of the truth. A UTM position is an easting and a northing in metres. Mcity lies between 84° W and 78° W, in zone **17N**.

UTM coordinates are large numbers, hundreds of thousands of metres east and millions north. That causes trouble in software that uses 32-bit floats, such as RViz. A 32-bit float keeps only about 7 significant digits, so at 4.7 million metres it can't represent steps smaller than 0.5 m. The fix is to pick a local origin near the work area and subtract its UTM position from every point. The coordinates then stay small, and the full precision is kept.

</details>

<details>
<summary><b>Compass heading versus ENU yaw</b></summary>

A compass heading and a ROS yaw both describe which way the vehicle points, but they are measured differently.

| | Zero points | Grows |
|---|---|---|
| Compass heading $h$ | North | Clockwise |
| ENU yaw $\psi$ | East | Counter-clockwise |

The conversion is a single formula, in degrees.

$$
\psi = 90^\circ - h
$$

| Facing | Compass heading | ENU yaw |
|---|---|---|
| North | 0° | 90° |
| East | 90° | 0° |
| South | 180° | −90° |
| West | 270° | −180° |

Mixing the two up is a classic bug. The shuttle then drives as if its map were mirrored and rotated.

</details>

## Design

### The tree

```mermaid
flowchart TD
    map["map"] -->|"shuttle_tf_node<br/>(dynamic, from GNSS)"| base["base_link"]
    base -->|"robot_state_publisher<br/>(static, from the URDF)"| chassis["chassis"]
    chassis --> velodyne["velodyne<br/>(LiDAR, tilted 15° down)"]
    chassis --> gps1["gps_frame_1<br/>(front antenna)"]
    chassis --> gps2["gps_frame_2<br/>(rear antenna)"]
    chassis --> wheels["wheel and steering frames"]
```

- `map` is a flat frame in metres, with its origin at a fixed point at Mcity and its axes pointing east and north.
- `base_link` is the shuttle's reference point, the midpoint between the front and rear axles. Its x axis points forward.
- The sensor frames come from the shuttle's URDF, which `robot_state_publisher` publishes as static transforms. They never depend on localization. `lidar_node` relies on that to correct the LiDAR's tilt (see [[LiDAR Obstacle Detection]]).

On the real shuttle there is no wheel odometry, so the tree has no `odom` frame. `shuttle_tf_node` publishes `map → base_link` directly.

### From a GNSS fix to a transform

`shuttle_tf_node` listens to `/gnss/fix` and `/gnss/heading_deg` from `beacon_node`. It keeps the latest heading, and on every fix it runs four steps.

1. **Project.** Lanelet2's `UtmProjector` converts the fix's latitude and longitude into UTM metres around the map origin. The result is the front antenna's position $(x_a, y_a)$ in `map`.
2. **Convert the heading.** The compass heading $h$ becomes an ENU yaw, $\psi = 90^\circ - h$, in radians.
3. **Move back to `base_link`.** The fix is the antenna's position, not `base_link`'s. The node subtracts the antenna's offset $(o_x, o_y)$, measured in the vehicle frame and rotated into the map by the yaw.
4. **Publish** the `map → base_link` transform, with translation $(x_b, y_b, 0)$, a yaw-only quaternion, and the fix's timestamp.

Step 3 in full is

$$
\begin{bmatrix} x_b \\ y_b \end{bmatrix} = \begin{bmatrix} x_a \\ y_a \end{bmatrix} - \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} o_x \\ o_y \end{bmatrix}
$$

The front antenna sits about 1.04 m ahead of `base_link` on the centre line. Skipping this step would put the shuttle's reference point a metre ahead of where it really is, in whichever direction the shuttle faces.

> [!IMPORTANT]
> `waypoint_node` projects GNSS fixes with the same UTM projector and the same map origin. If the two nodes used different origins, the route and the shuttle's pose would be shifted against each other, and the controller would chase a path that isn't there.

### Simulation mode

In simulation, the simulator's `ros2_control` already publishes `odom → base_link` from its wheel odometry. If `shuttle_tf_node` also published `map → base_link`, the frame `base_link` would have two parents. That breaks the tree, and TF2 would reject one of the two transforms without a clear error.

With `use_sim_mode` set to `true`, the node publishes `map → odom` instead, which is the standard place for a GNSS correction (REP 105). It looks up the latest `odom → base_link` and computes the correction that makes the whole chain agree with GNSS.

$$
T_{\text{map},\text{odom}} = T_{\text{map},\text{base}} \; T_{\text{odom},\text{base}}^{-1}
$$

Here "base" stands for `base_link`, and $T_{\text{map},\text{base}}$ is the pose computed from GNSS in the steps above. The chain `map → odom → base_link` then puts the shuttle where GNSS says it is, while the odometry keeps the motion smooth between fixes.

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `use_sim_mode` | `false` | `true` publishes `map → odom` instead of `map → base_link` |
| `gnss.offset_x` | 1.041 m | How far the front antenna sits ahead of `base_link` |
| `gnss.offset_y` | 0.0 m | How far the front antenna sits to the left of `base_link` |
| `map_origin_lat` | 42.3005 | Latitude of the `map` origin |
| `map_origin_lon` | −83.6987 | Longitude of the `map` origin |

### Running and health

```bash
ros2 launch nift_sensor shuttle_tf.launch.py
ros2 run tf2_ros tf2_echo map base_link      # the pose should follow the shuttle
```

The node reports its health through ROS diagnostics under the name `TF Bridge`. It warns while it waits for the first fix. It reports an error, `GNSS STALE`, when no fix has arrived for more than 2 seconds. Because `beacon_node` goes silent instead of repeating old positions, a GNSS outage shows up here too (see [[GNSS RTK and Octane]]).

## References

- REP 103, "Standard Units of Measure and Coordinate Conventions": https://www.ros.org/reps/rep-0103.html
- REP 105, "Coordinate Frames for Mobile Platforms": https://www.ros.org/reps/rep-0105.html
- ROS 2 Humble, "Tf2" concepts: https://docs.ros.org/en/humble/Concepts/Intermediate/About-Tf2.html
- ROS 2 Humble, "Introducing tf2" tutorial: https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Introduction-To-Tf2.html
- Lanelet2, including its projection module: https://github.com/fzi-forschungszentrum-informatik/Lanelet2
- Universal Transverse Mercator coordinate system: https://en.wikipedia.org/wiki/Universal_Transverse_Mercator_coordinate_system
