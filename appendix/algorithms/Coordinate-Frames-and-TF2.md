# Coordinate Frames and TF2

> How a robot keeps track of where every coordinate frame is, and how a GNSS position becomes a pose on a flat map. Used by: [[shuttle_tf_node]], [[localization_node]], [[lidar_node]], [[waypoint_node]]

Every part of a vehicle sees the world from its own point of view. A LiDAR reports an obstacle 5 m in front of the LiDAR. A GNSS receiver reports a position in latitude and longitude. A planner draws its route on a fixed, flat map, and a controller needs to know where the vehicle is on that map. Before any of these pieces can work together, their numbers have to be converted into a common frame. TF2 is the ROS 2 library that does this.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/coordinate_frames-intro-dark.svg">
  <img alt="LiDAR points and the GNSS fix are both converted into one map frame" src="images/diagrams/coordinate_frames-intro-light.svg">
</picture>

## 1. Concepts

<details>
<summary><b>Coordinate frames and transforms</b></summary>

A coordinate frame is an origin plus three perpendicular axes. A position only means something together with the frame it is measured in.

A transform between two frames is a rotation $`R`$ and a translation $`\mathbf{t}`$. The transform from frame $`A`$ to frame $`B`$, written $`T_{AB}`$, describes where $`B`$ sits inside $`A`$. It converts a point measured in $`B`$ into the same point measured in $`A`$.

$`\displaystyle \mathbf{p}_A = R_{AB}\,\mathbf{p}_B + \mathbf{t}_{AB}`$

It is handy to pack both parts into one 4×4 homogeneous matrix. A point then gets a fourth coordinate equal to 1, and a transform becomes a single matrix product.

$`\displaystyle T_{AB} = \begin{bmatrix} R_{AB} & \mathbf{t}_{AB} \\ \mathbf{0}^\top & 1 \end{bmatrix}`$

Two rules make transforms easy to combine.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/coordinate_frames-rules-dark.svg">
  <img alt="Chaining and inverting transforms" src="images/diagrams/coordinate_frames-rules-light.svg">
</picture>

- **Chaining.** To go from $`C`$ to $`A`$ through $`B`$, multiply the transforms, $`T_{AC} = T_{AB}\,T_{BC}`$.
- **Inverting.** To go the other way, invert the transform, $`T_{BA} = T_{AB}^{-1}`$. For a rigid transform the inverse is cheap, with rotation $`R^\top`$ and translation $`-R^\top\mathbf{t}`$.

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

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/coordinate_frames-rep105-dark.svg">
  <img alt="REP 105: map to odom to base_link, or map to base_link without odometry" src="images/diagrams/coordinate_frames-rep105-light.svg">
</picture>

The usual chain is `map → odom → base_link`. Wheel odometry provides the smooth `odom → base_link`. A localization system such as GNSS provides `map → odom`, which absorbs the drift. A robot without odometry can skip `odom` and publish `map → base_link` directly.

</details>

<details>
<summary><b>The TF2 tree</b></summary>

TF2 stores all frames in a tree. Every frame has exactly one parent, except the root, and there are no loops. Because the tree has a single path between any two frames, TF2 can always find the transform between them by chaining and inverting along that path.

Transforms come in two kinds.

- **Static transforms** never change, like a sensor bolted to the chassis. They are published once on `/tf_static`, and late subscribers still receive them.
- **Dynamic transforms** change over time, like a vehicle moving on the map. They are published again and again on `/tf`, each with a timestamp.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/coordinate_frames-tf2-dark.svg">
  <img alt="Broadcasters publish transforms, a listener fills a buffer, the node looks them up" src="images/diagrams/coordinate_frames-tf2-light.svg">
</picture>

A node publishes transforms with a broadcaster. A node that needs transforms creates a buffer and a listener. The listener subscribes to `/tf` and `/tf_static` and fills the buffer, which keeps a few seconds of history. The node then calls `lookup_transform(target, source, time)`. Asking for time zero means "the latest available". Asking for a specific time lets TF2 interpolate between stored transforms, so a LiDAR scan can be transformed with the pose from the moment it was taken. Asking for a time outside the stored history raises an error instead of guessing.

> [!WARNING]
> "The latest available" has no age limit. If a broadcaster stops, a lookup at time zero keeps returning its last transform. A node that must not act on an old pose has to check the stamp itself, or watch the source topic.

A frame with two parents breaks the tree. TF2 then rejects one of the two transforms, often without a clear error. So exactly one node may publish each parent to child link.

A few tools help when the tree doesn't look right.

```bash
ros2 run tf2_tools view_frames             # draw the whole tree into frames.pdf
ros2 run tf2_ros tf2_echo map base_link    # print one transform as it updates
```

In RViz, the TF display shows every frame as a set of axes.

</details>

<details>
<summary><b>Quaternions</b></summary>

ROS stores rotations as quaternions, four numbers $`(x, y, z, w)`$ with $`x^2 + y^2 + z^2 + w^2 = 1`$. Three angles such as roll, pitch and yaw are easier to read, but they have a singularity. When the pitch reaches 90°, roll and yaw describe the same motion and one degree of freedom is lost, which is called gimbal lock. Quaternions have no such point, they combine with a simple product, and they interpolate smoothly between two orientations.

A ground vehicle mostly turns about the vertical axis. A pure yaw $`\psi`$ about z has a simple quaternion.

$`\displaystyle q = \left(0,\ 0,\ \sin\tfrac{\psi}{2},\ \cos\tfrac{\psi}{2}\right)`$

Getting the yaw back from any quaternion uses this formula.

$`\displaystyle \psi = \operatorname{atan2}\!\left(2(wz + xy),\ 1 - 2(y^2 + z^2)\right)`$

[[shuttle_tf_node]] uses the first to publish its transform, and [[waypoint_node]] uses the second to read the heading back from TF.

</details>

<details>
<summary><b>Map projections and UTM</b></summary>

Latitude and longitude are angles on a curved Earth (see [[GNSS RTK]]). A planner and a controller want flat x and y coordinates in metres. A map projection converts one into the other. No projection keeps every distance and angle exactly, but over a small area the errors can be made tiny.

```text
lat, lon (degrees)  →  UTM easting, northing (metres, very large)  →  local x, y (metres, small)
```

UTM (Universal Transverse Mercator) splits the world into 60 zones, each 6° of longitude wide, and projects each zone onto its own flat grid. Inside a zone, distances are within about 0.1% of the truth. A UTM position is an easting and a northing in metres. Mcity lies between 84° W and 78° W, in zone **17N**.

UTM coordinates are large numbers, hundreds of thousands of metres east and millions north. That causes trouble in software that uses 32-bit floats, such as RViz. A 32-bit float keeps only about 7 significant digits, so at 4.7 million metres it can't represent steps smaller than 0.5 m. The fix is to pick a local origin near the work area and subtract its UTM position from every point. The coordinates then stay small, and the full precision is kept.

Every node that projects positions must use the same projection and the same origin. Two different origins shift the two sets of coordinates against each other.

</details>

<details>
<summary><b>Grid convergence</b></summary>

A UTM grid's "north" (its y axis) points to true north only along the zone's central meridian. Away from it, the grid is rotated against true north by the grid convergence angle $`\gamma`$. A good approximation is

$`\displaystyle \gamma \approx (\lambda - \lambda_0)\sin\varphi`$

with $`\lambda_0`$ the zone's central meridian and $`\varphi`$ the latitude. Zone 17 has its central meridian at 81° W. At Mcity, about 2.7° west of it at 42.3° N, that gives about 1.8°.

A heading measured against true north, such as a compass or a two-antenna GNSS heading, is therefore off by $`\gamma`$ when it is drawn on the UTM grid. Over a few metres that is small. At 10 m ahead, 1.8° moves a point sideways by about 31 cm.

</details>

<details>
<summary><b>Compass heading versus ENU yaw</b></summary>

A compass heading and a ROS yaw both describe which way the vehicle points, but they are measured differently.

```text
                 N   compass 0°, ENU yaw 90°
                 ^ y
                 |
  W  ------------+------------>  E   compass 90°, ENU yaw 0°
                 |             x
                 |
                 S   compass 180°, ENU yaw −90°

  compass grows clockwise, ENU yaw grows counter-clockwise
```

The conversion is a single formula, in degrees.

$`\displaystyle \psi = 90^\circ - h`$

| Facing | Compass heading | ENU yaw |
|---|---|---|
| North | 0° | 90° |
| East | 90° | 0° |
| South | 180° | −90° |
| West | 270° | −180° |

Mixing the two up is a classic bug. The vehicle then drives as if its map were mirrored and rotated.

</details>

<details>
<summary><b>Correcting odometry with GNSS (map → odom)</b></summary>

A robot that has both odometry and GNSS shouldn't publish `map → base_link` from GNSS. Its odometry already publishes `odom → base_link`, and `base_link` would get two parents. The standard place for the GNSS correction is `map → odom` (REP 105).

The localization node computes the pose from GNSS, $`T_{\text{map},\text{base}}`$, looks up the latest odometry $`T_{\text{odom},\text{base}}`$, and publishes the correction that makes the whole chain agree with GNSS.

$`\displaystyle T_{\text{map},\text{odom}} = T_{\text{map},\text{base}} \; T_{\text{odom},\text{base}}^{-1}`$

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/coordinate_frames-map-odom-dark.svg">
  <img alt="The GNSS pose and the odometry give the map to odom correction" src="images/diagrams/coordinate_frames-map-odom-light.svg">
</picture>

Here "base" stands for `base_link`. The chain `map → odom → base_link` then puts the robot where GNSS says it is, while the odometry keeps the motion smooth between fixes.

</details>

## 2. In our stack

The shuttle has no wheel odometry, on the vehicle or in CARLA, so it skips `odom`. [[shuttle_tf_node]] publishes `map → base_link` directly from GNSS, with a UTM zone 17N projection around a fixed origin near Mcity. It corrects for the grid convergence: at startup it projects a point just north of the origin and uses that direction as true north on the map, so a compass heading of 90° becomes a map yaw of about −1.8°. In the `ekf` localization mode, [[localization_node]] publishes the transform instead. It projects both antennas onto the map and takes the heading from the line between them, so the convergence never enters. The vehicle model publishes the static transforms from `base_link` to each sensor, which [[lidar_node]] uses to correct the LiDAR's 15° tilt. [[waypoint_node]] reads `map → base_link` back from TF and projects with the same origin.

The frame tree, the antenna offset and the exact steps are on the [[shuttle_tf_node]] page.

## 3. References

- REP 103, "Standard Units of Measure and Coordinate Conventions": https://www.ros.org/reps/rep-0103.html
- REP 105, "Coordinate Frames for Mobile Platforms": https://www.ros.org/reps/rep-0105.html
- ROS 2 Humble, "Tf2" concepts: https://docs.ros.org/en/humble/Concepts/Intermediate/About-Tf2.html
- ROS 2 Humble, "Introducing tf2" tutorial: https://docs.ros.org/en/humble/Tutorials/Intermediate/Tf2/Introduction-To-Tf2.html
- Lanelet2, including its projection module: https://github.com/fzi-forschungszentrum-informatik/Lanelet2
- Universal Transverse Mercator coordinate system: https://en.wikipedia.org/wiki/Universal_Transverse_Mercator_coordinate_system
- Grid convergence (meridian convergence): https://en.wikipedia.org/wiki/Transverse_Mercator_projection#Convergence
