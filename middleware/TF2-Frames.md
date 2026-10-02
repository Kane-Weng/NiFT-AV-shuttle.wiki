# TF2 Frames

> One-line summary. Layer: Middleware. Code: [`nift_sensor/shuttle_tf_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/shuttle_tf_node.py)

## Functionality

<!-- Why a robot needs coordinate frames. Each sensor measures in its own frame, the planner works in a fixed map frame, and the controller needs the shuttle's pose in that map. TF2 keeps every transform between frames in one place, so any node can convert between any two frames. -->

## Concepts

<!-- One <details> block per topic. Draft into the ones you want and delete the rest. -->

<details>
<summary><b>Coordinate frames and transforms</b></summary>

<!-- A transform is a rotation plus a translation. Homogeneous 4x4 matrices. Chaining transforms along a path of frames, and inverting one. -->

</details>

<details>
<summary><b>ROS frame conventions</b></summary>

<!-- REP 103: x forward, y left, z up, and ENU (east, north, up) for world frames. REP 105: map, odom and base_link, and what each one promises. map is global but can jump, odom is smooth but drifts. -->

</details>

<details>
<summary><b>The TF2 tree</b></summary>

<!-- Every frame has exactly one parent. Static versus dynamic transforms. Broadcasters, buffers and listeners. Looking up a transform at a given time. Tools: ros2 run tf2_tools view_frames, ros2 run tf2_ros tf2_echo map base_link. -->

</details>

<details>
<summary><b>Quaternions</b></summary>

<!-- Why ROS stores rotations as quaternions instead of angles. Getting yaw back from a quaternion, the atan2 formula the code uses. -->

</details>

<details>
<summary><b>Map projections and UTM</b></summary>

<!-- Turning latitude and longitude into metres on a flat map. UTM zones (Mcity is in zone 17N). A local origin keeps the numbers small. -->

</details>

<details>
<summary><b>Compass heading versus ENU yaw</b></summary>

<!-- A compass heading has 0 at North and grows clockwise. A ROS yaw has 0 at East and grows counter-clockwise. So yaw = 90° − heading. A small diagram or math block fits here. -->

</details>

## Design

<!-- How the stack builds its TF tree.
- The tree. map → base_link comes from shuttle_tf_node, using GNSS. base_link → sensor frames (e.g. velodyne) are static and come from the URDF through robot_state_publisher. A Mermaid diagram of the tree fits here.
- shuttle_tf_node's chain: lat/lon → UTM with lanelet2's UtmProjector around the map origin → subtract the antenna offset, rotated by the heading → base_link position → map → base_link transform with the heading as yaw.
- In simulation it publishes map → odom instead, because the simulator already publishes odom → base_link, and a frame can't have two parents.
- Parameters: gnss.offset_x, gnss.offset_y, map_origin_lat, map_origin_lon. Check which value of gnss.offset_x is right before writing it here.
- Diagnostics: GNSS STALE when no fix arrives.
-->

## References

<!-- Candidates (check each link before keeping it):
- REP 103, Standard Units of Measure and Coordinate Conventions: https://www.ros.org/reps/rep-0103.html
- REP 105, Coordinate Frames for Mobile Platforms: https://www.ros.org/reps/rep-0105.html
- ROS 2 Humble, "Tf2" concepts: https://docs.ros.org/en/humble/Concepts/Intermediate/About-Tf2.html
- Lanelet2 (projection module): https://github.com/fzi-forschungszentrum-informatik/Lanelet2
-->
