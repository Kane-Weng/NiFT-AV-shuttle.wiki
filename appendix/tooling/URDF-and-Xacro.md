# URDF and Xacro

> How ROS describes a robot's body: links, joints and frames in URDF, the xacro macros that write it, and the node that turns it into TF. Used by: [[shuttle_description]], [[lidar_node]], [[shuttle_tf_node]]

A robot is a set of rigid parts that are bolted or hinged together. Software needs to know that shape. A LiDAR mounted 1.5 m ahead of the axle sees the world from there, and every point it reports has to be moved into the vehicle's frame before a planner can use it. ROS keeps this knowledge in one file per robot, the robot description, written in URDF. Nodes don't read the file themselves. A standard node publishes it as transforms, and everyone else asks TF.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/urdf_xacro-pipeline-dark.svg">
  <img alt="xacro expands the macro files into URDF, and robot_state_publisher turns it and the joint states into TF" src="images/diagrams/urdf_xacro-pipeline-light.svg">
</picture>

<sub>Each outer box is a stage, read left to right.</sub>

## 1. Concepts

<details>
<summary><b>Links and joints</b></summary>

URDF (Unified Robot Description Format) is an XML format with two building blocks. A **link** is a rigid body: a chassis, a wheel, a sensor. A **joint** connects exactly two links, a parent and a child, so the links and joints form a tree with one root.

Each joint has an **origin**, the position (`xyz`, in metres) and orientation (`rpy`, roll, pitch and yaw in radians) of the child relative to the parent. Movable joints also have an **axis** to move about, and most have limits.

| Joint type | Moves | Example |
|---|---|---|
| `fixed` | never | a LiDAR bolted to the roof |
| `continuous` | turns without limit | a wheel on its axle |
| `revolute` | turns between a lower and an upper limit | a steering knuckle, ±15° |
| `prismatic` | slides between limits | a lift |
| `floating`, `planar` | 6 or 3 degrees of freedom | rarely used; a mobile base is usually placed by TF instead |

A `<mimic>` tag makes one joint follow another, scaled and offset. It is the usual way to tie the right steering knuckle to the left.

```xml
<joint name="laser_joint" type="fixed">
  <parent link="chassis"/>
  <child link="velodyne"/>
  <origin xyz="1.53 0 0.96" rpy="0 0.2618 0"/>
</joint>
```

</details>

<details>
<summary><b>Frames</b></summary>

Every link defines a coordinate frame with the same name. The joint origin is the transform from the parent's frame to the child's, so the tree of links is also a tree of frames. That is exactly the shape that TF2 uses, which is why a URDF fits into TF without any conversion.

ROS fixes the axis conventions in [REP 103](https://www.ros.org/reps/rep-0103.html): x forward, y left, z up, angles counter-clockwise. [REP 105](https://www.ros.org/reps/rep-0105.html) names the frames of a mobile robot. `base_link` is fixed to the body and is usually the URDF's root. `base_footprint` is its projection on the ground. `odom` and `map` are world frames, and the localization publishes them above `base_link`, outside the URDF.

> [!IMPORTANT]
> **One parent per frame.** TF is a tree. If the URDF gives `base_link` a parent and the localization publishes `map → base_link` too, the tree breaks. Keep the URDF's root at `base_link` and let the localization own everything above it.

The [[Coordinate Frames and TF2]] page explains transforms, chaining and lookups.

</details>

<details>
<summary><b>Visual, collision and inertial</b></summary>

A link can carry three descriptions of its body, each with its own origin.

- **`<visual>`** is what RViz draws: a `box`, `cylinder` or `sphere`, or a `mesh` file (STL, DAE) with a `<material>` colour. A link may have several visuals.
- **`<collision>`** is the shape a physics engine or a motion planner checks for contact. It is usually simpler than the visual, because contact checks on a detailed mesh are slow.
- **`<inertial>`** holds the mass, the centre of mass and the 3×3 inertia tensor. Simulators such as Gazebo need it; RViz and TF ignore it.

For a solid box of mass $`m`$ and sides $`x`$, $`y`$, $`z`$, the inertia about its centre is diagonal.

$`\displaystyle I_{xx} = \frac{m}{12}(y^2 + z^2), \quad I_{yy} = \frac{m}{12}(x^2 + z^2), \quad I_{zz} = \frac{m}{12}(x^2 + y^2)`$

A cylinder of radius $`r`$ and length $`h`$ along z has $`I_{zz} = m r^2 / 2`$ and $`I_{xx} = I_{yy} = m(3r^2 + h^2)/12`$. Most projects keep these formulas in small xacro macros rather than computing them by hand.

</details>

<details>
<summary><b>Xacro</b></summary>

Plain URDF has no variables, no arithmetic and no way to reuse a block. A vehicle with four wheels repeats the same wheel four times, and every size is a literal number. Xacro (XML macros) fixes this. It is a preprocessor: the `xacro` command reads `.xacro` files and writes plain URDF.

| Feature | Syntax | Example |
|---|---|---|
| Property | `<xacro:property name="r" value="0.228"/>` | one named value, used as `${r}` |
| Expression | `${...}` | `${wheel_base / 2}`, `${radians(15)}`, `${pi/2}` |
| Macro | `<xacro:macro name="wheel" params="x y">` | a block with parameters, called as `<xacro:wheel x="1" y="0.4"/>` |
| Block parameter | `params="*origin"` and `<xacro:insert_block name="origin"/>` | pass a whole XML element into a macro |
| Include | `<xacro:include filename="lidar.xacro"/>` | split the robot into files |
| Package path | `$(find pkg)` | the install folder of a ROS package |
| Arguments | `<xacro:arg name="sim" default="false"/>` and `$(arg sim)` | values from the command line |
| Load YAML | `${xacro.load_yaml('file.yaml')}` | read a parameter file; keys become `veh.length` |
| Conditions | `<xacro:if value="${...}">` | include a block only sometimes |

Loading a YAML file is the most useful feature for a real vehicle. The same file that the Python nodes read can feed the URDF, so a size lives in one place.

```bash
xacro vehicle.urdf.xacro > vehicle.urdf     # expand
check_urdf vehicle.urdf                     # parse it and print the link tree
```

</details>

<details>
<summary><b>robot_state_publisher and joint states</b></summary>

`robot_state_publisher` is the standard node that turns a URDF into TF. It takes the URDF text as its `robot_description` parameter and does three things.

1. It publishes every fixed joint once on `/tf_static`. Static transforms are latched, so a node that starts later still gets them.
2. It subscribes to `/joint_states` (`sensor_msgs/JointState`, a position for each movable joint by name) and publishes the matching transforms on `/tf` each time a message arrives.
3. It republishes the URDF on the latched topic `/robot_description`, which RViz's RobotModel display reads.

A movable joint without a joint state has no transform, so its child frame is missing from TF. On a real robot, the drivers publish `/joint_states`. For a model on its own, `joint_state_publisher_gui` opens a window with one slider per movable joint and publishes them.

</details>

## 2. In our stack

[[shuttle_description]] describes the shuttle in four xacro files. `vehicle.xacro` loads `vehicle.yaml` from [[nift_common]] with `xacro.load_yaml`, so every size and sensor mount comes from that one file. The LiDAR and the GNSS antennas are fixed joints under `chassis`. The wheels turn on `continuous` joints, and the front wheels steer on `revolute` joints with a `<mimic>` tag on the right side.

[[nift_bringup]] starts `robot_state_publisher` in every mode. No node publishes `/joint_states` while the stack runs, so only the fixed frames reach TF, which is all the stack needs. [[lidar_node]] looks up `base_link → velodyne` to correct its points for the LiDAR's tilt. [[shuttle_tf_node]] publishes `map → base_link` from GNSS, above the URDF's root.

The public model uses boxes and cylinders sized from the real dimensions instead of CAD meshes. The collision and inertia blocks remain from an earlier Gazebo simulation and are unused today.

## 3. References

- [URDF specification](https://wiki.ros.org/urdf/XML), the elements and attributes of links and joints.
- [xacro](https://github.com/ros/xacro/wiki), the macro language and its Python expressions.
- [robot_state_publisher](https://github.com/ros/robot_state_publisher), the ROS 2 node.
- [REP 103](https://www.ros.org/reps/rep-0103.html) (units and axes) and [REP 105](https://www.ros.org/reps/rep-0105.html) (frames of mobile robots).
- [Articulated Robotics: Describing robots with URDF](https://articulatedrobotics.xyz/tutorials/ready-for-ros/urdf/), a friendly tutorial series.
