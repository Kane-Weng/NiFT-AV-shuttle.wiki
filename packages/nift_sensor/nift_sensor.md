# nift_sensor

> Perception and localization. It turns the GNSS beacons into position, heading and speed, anchors the shuttle in the map frame, and turns the LiDAR into obstacle polygons. Code: [`nift_sensor/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_sensor)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_sensor-role-dark.svg">
  <img alt="nift_sensor sits between the sensors and the planner and controller" src="images/diagrams/nift_sensor-role-light.svg">
</picture>

The package sits between the hardware and the planner. [[beacon_node]] reads the two GNSS beacons from Octane, checks the feed and publishes the accepted front and rear pair. Two nodes can turn that into the `map → base_link` transform. [[shuttle_tf_node]] does it directly, one transform per fix. [[localization_node]] runs a filter that predicts the pose to now, carries it across short GNSS gaps, and publishes its health on `/localization/status`. The launch picks which of the two publishes the transform. `lidar_node` is the perception path, and it takes the LiDAR's mounting pose from the static transforms of `robot_state_publisher`.

On the other side, [[waypoint_node]] plans the route from the shuttle's pose, and [[trajectory_controller]] follows it and stops for obstacles. One loop goes back the other way. `localization_node` listens to the controller's own drive commands and state, so it knows how we steer and brake between fixes.

The simulator replaces only what the hardware provides. In CARLA an Octane emulator feeds `beacon_node` over the same socket.io protocol, and CARLA's LiDAR feeds `/scan`. The nodes in this package run unchanged.

## 2. Nodes

| Node | What it does |
|---|---|
| [[beacon_node]] | Reads the front and rear RTK beacons from Octane, checks the feed, and publishes `/gnss/fix`, `/gnss/heading_deg`, `/gnss/vel` and the raw feed, or nothing when the data goes stale |
| [[shuttle_tf_node]] | Projects each fix onto the map, moves it from the antenna to `base_link`, and publishes `map → base_link` (`direct` mode) |
| [[localization_node]] | Fuses both antennas, the GNSS speed and our steering into a pose predicted to now, publishes `map → base_link` in `ekf` mode, and reports its health |
| [[lidar_node]] | Removes the ground from each scan, clusters what is left in front of the shuttle, and publishes one polygon per obstacle on `/obstacles` |
| [[octane_logger]] | A command line tool, not a ROS node. Records the raw Octane feed and the network link to a file |

Two modules have no node of their own. `gnss_hygiene.py` holds `beacon_node`'s feed checks, and `localization_filter.py` holds the filter that `localization_node` wraps (see [[Localization Filter]]). Both are free of ROS, so their tests run fast. `octane_client.py` holds the Octane helpers that `beacon_node`, `octane_logger` and the launch's preflight check share.

## 3. Launch files

The package has no launch file of its own. The system launch in [[nift_bringup]] starts its nodes as components, each switched on by the chosen profile.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_sensor-launch-dark.svg">
  <img alt="The system launch components that start each node" src="images/diagrams/nift_sensor-launch-light.svg">
</picture>

The `localization` and `filter` switches together set the localization mode. `localization` alone is `direct`, the default in every profile. `filter` alone is `ekf`, where `localization_node` publishes the transform and the controller follows its status. Both together are `shadow`, where `shuttle_tf_node` keeps the transform and the filter only records next to it. [[shuttle_tf_node]] has the table. The launch argument `gnss_checks:=false` turns `beacon_node`'s feed checks off.

`octane_logger` is run by hand, for example `ros2 run nift_sensor octane_logger`.

## 4. Configuration

| File | Feeds | Holds |
|---|---|---|
| `.env` ([`.env_example`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/.env_example)) | [[beacon_node]], [[octane_logger]] | Octane API key, server URL, namespace and the two beacon IDs. Never committed |
| [`config/beacon_node.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/beacon_node.yaml) | [[beacon_node]] | The stale gate timeout and the limits of the feed checks |
| [`config/localization.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/localization.yaml) | [[localization_node]] | Mode, GNSS delay, steering and brake inputs, publish rate, filter thresholds |
| [`config/shuttle_tf.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/shuttle_tf.yaml) | [[shuttle_tf_node]] | The antenna's sideways offset |
| [`config/perception.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/perception.yaml) | [[lidar_node]] | Voxel size, RANSAC, crop box, DBSCAN and cluster limits, for the shuttle. The simulation uses `nift_carla`'s `perception_carla.yaml` |

Values that must agree across the stack are not kept in these files. They come from [[nift_common]], which every package imports, so they can't drift apart.

- The map origin (`map_origin_lat`, `map_origin_lon`) comes from `site.py`. [[shuttle_tf_node]], [[localization_node]] and [[waypoint_node]] all project with it, so the route and the pose line up.
- The antenna lever arms (`gnss_front_x`, `gnss_rear_x`) come from `vehicle.yaml`. `shuttle_tf_node` uses the front one, `localization_node` both. They are not measured on the shuttle yet.
- `lidar_node`'s `base_link_height` and the shortest turning radius that `beacon_node`'s heading check allows come from `vehicle.yaml` too.

The launch also passes the map origin and the lever arms explicitly, from the same source, so the real shuttle and every simulation use one value.

The Python dependencies outside ROS, python-socketio and python-dotenv, are listed in [`requirements.txt`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/requirements.txt) with version ranges. NumPy, SciPy, scikit-learn, Open3D, Lanelet2 and `can_msgs` come through rosdep from `package.xml`.

## 5. Tests

The package has unit tests for the GNSS feed checks, the localization filter and node, the Octane helpers and the heading chain, plus the three standard ament linters. `lidar_node` has no unit tests yet. In total 130 tests run, and the copyright check is skipped until the source files carry a license header.

<details>
<summary>All 9 test files</summary>

| Test | Checks |
|---|---|
| `test_gnss_hygiene.py` | [[beacon_node]]'s feed checks on synthetic feeds shaped like the shuttle bags: turns, reversing, older epochs, stuck feeds, out-of-order stamps, swaps, jumps, RTK float scatter, re-anchoring, clock steps, the antenna distance learned while driving, `filter.bridge_s` against `reset_s` |
| `test_localization_filter.py` | The filter on synthetic drives: lag, gaps and bridging, backlogs, swaps, offsets, lever arm errors, braking, restarts |
| `test_localization_node.py` | [[localization_node]] wired to the raw feed, the speed, our CAN commands and the controller's telemetry |
| `test_octane_client.py` | `normalize()` on both payload formats, knots to m/s |
| `test_octane_logger.py` | [[octane_logger]]'s Wi-Fi parsing and per-antenna tracker |
| `test_shuttle_tf_heading.py` | A pose through `beacon_node`'s heading and [[shuttle_tf_node]] comes back unchanged, grid convergence included. Each fix is paired with its own sample's heading, also when a message is lost or late |
| `test_flake8.py` | Code style |
| `test_pep257.py` | Docstring style |
| `test_copyright.py` | License header. Skipped until the source files carry one |

</details>

```bash
pip3 install -r src/nift_sensor/requirements.txt
colcon build --packages-up-to nift_sensor
colcon test --packages-select nift_sensor && colcon test-result --verbose
```

CI runs the same build and tests for every package on each push.
