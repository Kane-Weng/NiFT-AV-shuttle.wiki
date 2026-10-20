# shuttle_description

> The shuttle as a robot model: its body, wheels, steering joints, LiDAR and GNSS antennas, written in xacro and published as the static part of the TF tree. It also holds the RViz configs the whole stack uses. Code: [`nift_simulation/shuttle_description/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_simulation/shuttle_description)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_description-role-dark.svg">
  <img alt="vehicle.yaml feeds the xacro model, robot_state_publisher turns it into static TF, and lidar_node and RViz use the result" src="images/diagrams/shuttle_description-role-light.svg">
</picture>

<sub>Each outer box is a stage, read left to right.</sub>

A robot's software needs to know where its sensors sit on the body. The LiDAR sees an obstacle 5 m ahead of the LiDAR, but the planner needs it relative to the vehicle, and later relative to the map. A robot description answers that question once, for every node. ROS describes robots in URDF, an XML format of links and joints, and most projects write it in xacro, a macro language that expands into URDF. The [[URDF and Xacro]] page explains both.

This package has no nodes of its own. [[nift_bringup]] runs `xacro` on `vehicle.urdf.xacro` in every mode, on the shuttle and in simulation, and hands the result to `robot_state_publisher`. That node publishes every fixed joint once on `/tf_static` and the whole model on `/robot_description`. [[lidar_node]] uses the `base_link → velodyne` transform to move its points into the vehicle frame, and RViz draws the model from `/robot_description`.

The numbers don't live here. Every size and mount comes from `vehicle.yaml` in [[nift_common]], which the xacro files load with `xacro.load_yaml`. The CARLA bridge in [[nift_carla]] places its simulated LiDAR and antennas from the same file, so the simulated sensors sit exactly where the URDF says.

## 2. The model

### 2.1 Frames

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_description-tree-dark.svg">
  <img alt="The URDF tree under base_link, with map to base_link added by shuttle_tf_node" src="images/diagrams/shuttle_description-tree-light.svg">
</picture>

<sub>Arrows point from parent to child.</sub>

`base_link` is the root of the URDF. It sits halfway between the axles, 0.9525 m above the ground, with x forward, y to the left and z up, as [REP 103](https://www.ros.org/reps/rep-0103.html) asks. `base_footprint` is the point on the ground right below it, which is handy for drawing things on the road. `chassis` carries the body and every sensor.

`base_link` has no parent in the URDF on purpose. [[shuttle_tf_node]] publishes `map → base_link` from the GNSS fix, and a frame in TF can have only one parent. If the URDF also gave `base_link` a parent, the tree would split in two and `base_footprint` would drop off it.

| Frame | Where, in `base_link` | Joint | Used by |
|---|---|---|---|
| `velodyne` | 1.53 m ahead, 0.96 m up, tilted 15° down | fixed | [[lidar_node]], the CARLA LiDAR |
| `gps_frame_1` | 1.041 m ahead, 0.96 m up | fixed | the front antenna, [[shuttle_tf_node]] |
| `gps_frame_2` | 1.041 m behind, 0.96 m up | fixed | the rear antenna |
| `base_footprint` | 0.9525 m below | fixed | ground markers in RViz |

The wheels hang off the chassis through movable joints. The back wheels turn on `continuous` joints. Each front wheel sits on a steering link, which turns on a `revolute` joint limited to ±15°, the shuttle's full lock. The right side copies the left through `<mimic>` tags. That is the shape of an Ackermann vehicle, and it lets a joint slider turn the steering frames in RViz.

> [!NOTE]
> **No joint states while the stack runs.** No node in the stack publishes `/joint_states`, so `robot_state_publisher` can't place the wheel and steering frames, and they are missing from TF. Nothing needs them. For that reason the wheels are drawn on the `chassis` link, which is fixed, instead of on their own links.

### 2.2 Geometry

The body is a set of plain boxes with the shuttle's real outer size, 3.055 m long, 1.588 m wide and 1.905 m tall. A white lower body runs from the floor (0.475 m above the ground) to the belt line, a smoked glass cabin sits on top, and a white roof closes it at the full height. An orange strip marks the front bumper, so the heading reads at a glance. The wheels are dark grey cylinders with the real radius of 0.228 m, 2.082 m apart front to back. The body is centred between the two overhangs, not on `base_link`, because the front and rear overhangs differ by a few millimetres.

The glass cabin is its own link, `chassis_glass`. RViz gives one transparency to every visual of a link, and only the glass should be see-through.

Each link also has a collision box and inertia values. Nothing in the stack uses them today. They are left over from the Gazebo simulation the project used before CARLA, and they cost nothing to keep.

> [!NOTE]
> The team's CAD meshes of the shuttle are not part of this repository, so the public model uses boxes. Every frame and every sensor mount is the same as in the mesh version.

## 3. RViz configs

| Config | Opened by | Shows |
|---|---|---|
| `navigation.rviz` | the `rviz` component of [[nift_bringup]] | the operator view: Lanelet2 map, planned route, start and goal, LiDAR points and obstacles, the model, and the three panels from [[nift_rviz_plugins]] |
| `navigation_topdown.rviz` | the same, with `rviz_layout:=split` | a second, render-only window that follows the shuttle from above, with no panels, so there is only one teleop publisher |
| `robot_view.rviz` | `robot_view.launch.py` | the model and its TF frames |

The navigation configs save five camera views: Chase, Chase high, Top-down, Map and Orbit. The Navigation panel's view buttons switch between them. A "Satellite overlay" display draws an aerial image under the map when one is published on `/satellite/robot_description`. The image itself is not part of the repository, so the display stays empty by default.

## 4. Launch files

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/shuttle_description-launch-dark.svg">
  <img alt="robot_view.launch.py starts a joint slider window, robot_state_publisher and RViz" src="images/diagrams/shuttle_description-launch-light.svg">
</picture>

`robot_view.launch.py` shows the model on its own. `joint_state_publisher_gui` opens a window with one slider per movable joint and publishes `/joint_states`, so the wheel and steering frames turn in the TF display as you drag. The drawn wheels stay put, because they belong to the fixed `chassis` link. It takes three arguments.

<details>
<summary>The 3 launch arguments</summary>

| Argument | Default | Meaning |
|---|---|---|
| `description_file` | `vehicle.urdf.xacro` | Which file in `description/` to expand |
| `gui` | `true` | Start the slider window and RViz |
| `use_sim_time` | `false` | Pass `true` only next to a simulator that publishes `/clock`. All three nodes take it |

</details>

```bash
ros2 launch shuttle_description robot_view.launch.py
```

`robot_view.rviz` uses `base_link` as its fixed frame, because this launch file publishes no `map` frame. Until October 2026 it used `map`, and `use_sim_time` defaulted to true, so the view showed nothing on the shuttle without changes by hand.

## 5. Configuration

There is nothing to configure in this package. To change a size or a sensor mount, edit `vehicle.yaml` in [[nift_common]] and relaunch, because the URDF is built when `xacro` runs. A test in `nift_common` checks that the xacro files keep no copies of those numbers and that the expanded URDF puts the antennas, the LiDAR and the wheels where the YAML says.

<details>
<summary>The xacro files</summary>

| File | Holds |
|---|---|
| `vehicle.urdf.xacro` | The entry point. It includes the three files below |
| `vehicle.xacro` | `base_link`, `base_footprint`, `chassis`, `chassis_glass`, the wheel and steering joints. Loads `vehicle.yaml` as `veh` |
| `lidar.xacro` | `velodyne` and its tilted fixed joint |
| `gps.xacro` | A `gps_beacon` macro, called twice for `gps_frame_1` and `gps_frame_2` |
| `colors.xacro` | Named materials (white, orange, dark grey, smoked glass, ...) |
| `inertial_macros.xacro` | Inertia of a box, a cylinder and a sphere from their size and mass |

</details>

## 6. Tests

`test/test_description.py` builds the URDF from the package's sources and checks that `base_link` is its only root, so `map → base_link` from the localization never gives it a second parent. It also checks that every frame the RViz configs name is one the stack publishes, and that `robot_view.launch.py` defaults to wall time. The checks of the numbers against `vehicle.yaml` live in `nift_common`'s `test_consistency.py`, as described above. To check the model by hand, expand it and parse it.

```bash
xacro $(ros2 pkg prefix shuttle_description)/share/shuttle_description/description/vehicle.urdf.xacro > /tmp/shuttle.urdf
check_urdf /tmp/shuttle.urdf
```

## 7. Credits

The two navigation RViz configs were co-written with Chun Ho (Jimmy) Wang.
