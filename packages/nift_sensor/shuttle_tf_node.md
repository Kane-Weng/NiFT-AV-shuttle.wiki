# shuttle_tf_node

> Turns each GNSS fix and heading straight into the `map → base_link` transform, the shuttle's pose on the map. It is the `direct` localization mode. Package: [[nift_sensor]]. Code: [`nift_sensor/shuttle_tf_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/shuttle_tf_node.py)

## 1. Functionality

The planner draws its route on a flat map in metres, and the controller needs to know where the shuttle is on that map. GNSS gives something else, the latitude and longitude of an antenna on the roof, plus a compass heading. `shuttle_tf_node` bridges the two. For every fix it projects the antenna's position onto the map, moves it back from the antenna to the shuttle's reference point, and publishes the result as the `map → base_link` transform. Every other node then asks TF2 where the shuttle is.

The package has a second way to produce the same transform. [[localization_node]] runs a filter that predicts the pose to now and carries it across short GNSS gaps. Only one of the two may publish `map → base_link`, so the system launch in [[nift_bringup]] picks a mode.

| Mode | Publishes `map → base_link` | Also runs | `trajectory_controller` follows |
|---|---|---|---|
| `direct` (default) | `shuttle_tf_node`, one transform per GNSS sample | nothing | the GNSS topics |
| `ekf` | `localization_node`, predicted to now at 50 Hz | nothing, this node is off | the filter's status |
| `shadow` | `shuttle_tf_node` as in `direct` | `localization_node` publishes only `/localization/odom` and its status | the GNSS topics |

This node is the simple, proven path. It has no model and no memory, so its pose is as old as the fix and freezes when the fixes stop. [[localization_node]] explains what the filter adds.

Frames, TF2, UTM and the heading conventions are explained in [[Coordinate Frames and TF2]]. This page covers how the node uses them.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_tf_node-interfaces-dark.svg">
  <img alt="shuttle_tf_node turns the GNSS fix and heading into map to base_link" src="images/diagrams/shuttle_tf_node-interfaces-light.svg">
</picture>

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/gnss/fix` | `lat 42.30051, lon −83.69872` | the front antenna is here | `sensor_msgs/NavSatFix` |
| `/gnss/heading_deg` | `92.0` | the shuttle faces just south of east | `std_msgs/Float64` |
| `/tf` `map → base_link` | `x 11.36, y −3.06, yaw −3.8°` | `base_link` sits 1.04 m behind the antenna, facing the same way | `geometry_msgs/TransformStamped` |

<details>
<summary>All 4 inputs and outputs, with types and rates</summary>

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `/gnss/fix` | `sensor_msgs/NavSatFix` | 50 Hz | Front antenna position. Held until the heading of the same sample arrives |
| in | `/gnss/heading_deg` | `std_msgs/Float64` | 50 Hz | Compass heading, 0° = true north, clockwise. Sends the transform for the fix held before it |
| out | `/tf` `map → base_link` | `geometry_msgs/TransformStamped` | one per sample | The shuttle's pose on the map, with the fix's timestamp |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Health under the name `TF Bridge` |

</details>

Both subscriptions use the sensor data QoS profile, to match [[beacon_node]].

## 3. Design

### 3.1 The tree

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_tf_node-tree-dark.svg">
  <img alt="The TF tree: map to base_link from GNSS, the sensor frames from the URDF" src="images/diagrams/shuttle_tf_node-tree-light.svg">
</picture>

- `map` is a flat frame in metres, with its origin at a fixed point at Mcity and its axes pointing east and north (UTM grid east and north).
- `base_link` is the shuttle's reference point, the midpoint between the front and rear axles. Its x axis points forward.
- `base_footprint` lies on the ground, 0.9525 m below `base_link`. `velodyne` is the LiDAR, tilted 15° down. `gps_frame_1` and `gps_frame_2` are the front and rear antennas.
- The sensor frames come from the shuttle's URDF, which `robot_state_publisher` publishes as static transforms. These frames never depend on localization. [[lidar_node]] relies on that to correct the LiDAR's tilt.

The shuttle has no wheel odometry, on the vehicle or in CARLA, so the tree has no `odom` frame. The parent of `base_link` comes from GNSS, through this node in `direct` and `shadow` mode, or through [[localization_node]] in `ekf` mode. The launch never starts both as publishers.

> [!NOTE]
> If a source of wheel odometry is added later, it will publish `odom → base_link`. The GNSS side would then have to publish `map → odom` instead, as REP 105 describes, so that `base_link` keeps a single parent. See [[Coordinate Frames and TF2]].

### 3.2 From a GNSS fix to a transform

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_tf_node-fix-dark.svg">
  <img alt="Each fix waits for the heading of its own sample, then is projected, moved back to base_link and published" src="images/diagrams/shuttle_tf_node-fix-light.svg">
</picture>

The node holds each fix (`gps_fix_callback`) until its sample's heading arrives (`heading_callback`), then runs four steps (`_publish_tf`).

1. **Project.** Lanelet2's `UtmProjector` converts the fix's latitude and longitude into UTM metres. The node subtracts the UTM position of the map origin, which it computes once at startup. The result is the front antenna's position $`(x_a, y_a)`$ in `map`.
2. **Convert the heading.** The compass heading $`h`$ is measured from true north, clockwise. The map's yaw is measured from its x axis, counter-clockwise. The node turns one into the other with $`\psi = \psi_N - h`$, where $`\psi_N`$ is the map yaw of true north at the origin. So step 3 uses the heading of the fix's own sample.
3. **Move back to `base_link`.** The fix is the antenna's position, not `base_link`'s. The node subtracts the antenna's offset $`(o_x, o_y)`$, measured in the vehicle frame and rotated into the map by the yaw.
4. **Publish** the `map → base_link` transform, with translation $`(x_b, y_b, 0)`$, a yaw-only quaternion, and the fix's timestamp.

Step 3 in full is

$`\displaystyle \begin{bmatrix} x_b \\ y_b \end{bmatrix} = \begin{bmatrix} x_a \\ y_a \end{bmatrix} - \begin{bmatrix} \cos\psi & -\sin\psi \\ \sin\psi & \cos\psi \end{bmatrix} \begin{bmatrix} o_x \\ o_y \end{bmatrix}`$

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_tf_node-offset-dark.svg">
  <img alt="The front antenna sits ahead of base_link on the centre line" src="images/diagrams/shuttle_tf_node-offset-light.svg">
</picture>

The front antenna sits about 1.04 m ahead of `base_link` on the centre line, so $`o_x`$ is about 1.04 m and $`o_y`$ is 0. Skipping this step would put the shuttle's reference point a metre ahead of where it really is, in whichever direction the shuttle faces.

> [!IMPORTANT]
> **Each fix with its own heading.** [[beacon_node]] sends each sample's fix, then its heading, so the node waits for the heading after each fix.

<details>
<summary><b>Why the node waits for the heading</b></summary>

The two messages have no common key, so the order is all the node has. A fix whose heading is lost is skipped. Until October 2026 it sent the transform on the fix, with the heading it already had, which was the previous sample's. In a turn that put the yaw about one sample behind, and after a GNSS gap the first transform used the heading from before the gap. The very first transform faced east, because no heading had come yet. Reruns of the reference routes on ROS show the change. Before it, about 80 % of the transforms in turns carried the previous tick's yaw. After it, 1 in 5,660 did.

</details>

> [!NOTE]
> **Why $`\psi_N`$ and not 90°.** UTM grid north and true north differ by the grid convergence, about 1.8° at Mcity, so true north points at map yaw 88.18° there. The node measures $`\psi_N`$ once at startup by projecting a point 0.001° north of the origin. With the plain $`90^\circ - h`$, the yaw was 1.8° off, and Pure Pursuit turned that into a steady offset of about 0.13 m to the right. See [[Coordinate Frames and TF2]].

> [!IMPORTANT]
> [[waypoint_node]] and [[localization_node]] project GNSS fixes with the same UTM projector and the same map origin, which all take from [[nift_common]]. If two nodes used different origins, the route and the shuttle's pose would be shifted against each other, and the controller would chase a path that isn't there.

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_tf_node-config-dark.svg">
  <img alt="The map origin acts on step 1, the antenna offset on step 3" src="images/diagrams/shuttle_tf_node-config-light.svg">
</picture>

The map origin acts on the projection in step 1. The antenna offset acts on step 3. Both defaults come from [[nift_common]]. The map origin is `site.py`'s 42.3005, −83.6987, near Mcity, and the offset is `vehicle.yaml`'s `gnss_front_x`, 1.041 m. The system launch passes both explicitly, from the same source, so one value serves the shuttle and every simulation. [`config/shuttle_tf.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/shuttle_tf.yaml) now holds only `gnss.offset_y`. Parameters are read once at startup.

<details>
<summary>All 4 parameters, with defaults</summary>

| Group | Parameter | Default | Meaning |
|---|---|---|---|
| Map origin | `map_origin_lat` | 42.3005 (`nift_common.site`) | Latitude of the `map` origin |
| | `map_origin_lon` | −83.6987 (`nift_common.site`) | Longitude of the `map` origin |
| Antenna offset | `gnss.offset_x` | 1.041 m (`vehicle.yaml` `gnss_front_x`) | How far the front antenna sits ahead of `base_link` |
| | `gnss.offset_y` | 0.0 m | How far the front antenna sits to the left of `base_link` |

</details>

> [!WARNING]
> **The antenna lever arm is not measured yet.** The 1.041 m in `vehicle.yaml` is what the URDF, both simulations, this node and [[localization_node]] all use. Driving data suggest the real value lies between 1.2 and 1.6 m. A wrong value shifts the pose along the heading by the error. Change it in `vehicle.yaml` only.

<details>
<summary><b>What to measure</b></summary>

Measure along the centre line, level with the ground, from the front axle (the line through the front wheel centres) to the centre of the front antenna, and from the rear axle to the centre of the rear antenna. `base_link` sits mid-wheelbase, 1.041 m from each axle. So `gnss_front_x` is 1.041 m plus the front antenna's distance ahead of the front axle, and `gnss_rear_x` is −1.041 m minus the rear antenna's distance behind the rear axle. Note any sideways offset from the centre line too.

</details>

## 5. Failure modes and health

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_tf_node-health-dark.svg">
  <img alt="Diagnostics states of TF Bridge: waiting for a fix, then for a heading, OK and stale" src="images/diagrams/shuttle_tf_node-health-light.svg">
</picture>

The node reports its health through ROS diagnostics under the name `TF Bridge`, with hardware ID `tf_broadcaster`. It warns with `Waiting for initial /gnss/fix` until the first fix arrives, then for the first heading. Then it reports OK with `Publishing map → base_link`. It reports the error `GNSS STALE` when no fix has arrived for more than 2 seconds. Because [[beacon_node]] goes silent instead of repeating old positions, a GNSS outage shows up here too.

<details>
<summary>Failure cases</summary>

| Problem | What the node does | What you see |
|---|---|---|
| No fixes yet | Publishes nothing | Diagnostics WARN. Lookups of `map → base_link` fail |
| Fixes stop | Stops publishing | Diagnostics ERROR after 2 s. TF keeps the last transform |
| Fix without a heading after it (start, lost message) | Sends nothing for that fix. The next fix replaces it | Diagnostics WARN until the first heading. Otherwise one sample later |
| Wrong `gnss.offset_x` | Moves the pose by the error, along the heading | The shuttle appears shifted forward or back on the map |
| Different map origin than `waypoint_node` | Nothing detects it | Route and pose don't line up |
| Started next to `localization_node` in `ekf` mode | Both publish `map → base_link` | The pose jumps between two parents. The launch prevents this |

</details>

> [!WARNING]
> TF2 keeps the last `map → base_link` after the fixes stop. A lookup at time zero still returns it. Nodes that drive the shuttle must watch the GNSS topics or the transform's stamp, not just whether the lookup succeeds.

The transform carries the fix's timestamp, which is Octane's time for the front beacon. Lookups at time zero, which `lidar_node` and `waypoint_node` use, don't depend on it.

## 6. Running and testing

The package has no launch file of its own. The system launch in [[nift_bringup]] starts the node as `shuttle_dynamic_broadcaster`, with `shuttle_tf.yaml`, the map origin and `gnss.offset_x`, whenever its `localization` component is on (`direct` and `shadow` mode). On its own:

```bash
ros2 run nift_sensor shuttle_tf_node
ros2 run tf2_ros tf2_echo map base_link      # the pose should follow the shuttle
ros2 run tf2_tools view_frames               # draws the tree into frames.pdf
```

In RViz, set the fixed frame to `map` and add the TF display. The `base_link` axes should sit between the axles, with x pointing the way the shuttle faces.

`test_shuttle_tf_heading.py` closes the loop with [[beacon_node]]. It places the shuttle at a map pose, turns its two antennas into latitude and longitude with the node's own projector, computes the heading with `beacon_node`'s formula, and checks that the node gives the same pose back. It also checks true north at the origin and that each transform carries its own sample's heading, also when a message is lost or late.

## 7. Background

- [[Coordinate Frames and TF2]] covers frames and transforms, REP 103 and 105, the TF2 tree, quaternions, UTM, grid convergence and compass versus ENU yaw.
- [[GNSS RTK]] explains where the fix and the two-antenna heading come from.
- [[Localization Filter]] explains the filter that replaces this node in `ekf` mode.
