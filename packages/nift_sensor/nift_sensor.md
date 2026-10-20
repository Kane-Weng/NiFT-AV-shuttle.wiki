# nift_sensor

> Perception and localization. It turns the GNSS beacons into position, heading and speed, the LiDAR into obstacle polygons, and anchors the shuttle in the map frame. Code: [`nift_sensor/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_sensor)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_sensor-role-dark.svg">
  <img alt="nift_sensor sits between the sensors and the planner and controller" src="images/diagrams/nift_sensor-role-light.svg">
</picture>

The package sits between the hardware and the planner. Its three nodes run side by side and don't depend on each other's code. `beacon_node` and `shuttle_tf_node` form the localization chain. `lidar_node` is the perception path, and it takes the LiDAR's mounting pose from the static transforms of `robot_state_publisher`. On the other side, [[waypoint_node]] plans the route from the shuttle's pose, and the trajectory controller (published later in [[nift_control]]) follows it and stops for obstacles.

The simulator replaces only what the hardware provides. In CARLA, an Octane emulator feeds `beacon_node` over the same socket.io protocol, and CARLA's LiDAR feeds `/scan`. The nodes in this package run unchanged.

## 2. Nodes

| Node | What it does |
|---|---|
| [[beacon_node]] | Reads the front and rear RTK beacons from Octane and publishes `/gnss/fix`, `/gnss/heading_deg` and `/gnss/vel`, or nothing when the data goes stale |
| [[shuttle_tf_node]] | Projects each fix onto the map, moves it from the antenna to `base_link`, and publishes `map → base_link` |
| [[lidar_node]] | Removes the ground from each scan, clusters what is left in front of the shuttle, and publishes one polygon per obstacle on `/obstacles` |

## 3. Launch files

The package has one launch file. The full system launch, which starts all three nodes with the rest of the stack, lives in [[nift_bringup]] and will be published later.

| File | Starts |
|---|---|
| [`launch/shuttle_tf.launch.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/launch/shuttle_tf.launch.py) | `shuttle_tf_node` with `shuttle_tf.yaml`, and a static `base_link → lidar_link` transform whose numbers are placeholders. See [[shuttle_tf_node]] for the node name mismatch with the YAML file |

`beacon_node` and `lidar_node` have no launch file of their own here. Run them with `ros2 run` as their pages show.

## 4. Configuration

| File | Feeds | Holds |
|---|---|---|
| `.env` ([`.env_example`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/.env_example)) | [[beacon_node]] | Octane API key, server URL, namespace and the two beacon IDs. Never committed |
| [`config/shuttle_tf.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/shuttle_tf.yaml) | [[shuttle_tf_node]] | Antenna offset and map origin |
| [`config/perception.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/perception.yaml) | [[lidar_node]] | Voxel size, RANSAC, crop box, DBSCAN and cluster limits |

No node in this package imports `shuttle_config.py` from [[nift_bringup]]. A few values must still agree with the rest of the stack, and today they are kept in step by hand.

- The map origin (`map_origin_lat`, `map_origin_lon`) must match the one in [[waypoint_node]], or the route and the pose are shifted against each other.
- `lidar_node`'s `base_link_height` (0.9525 m) must match the URDF's `base_footprint` joint.
- The antenna offset in `shuttle_tf_node` must match where the front antenna really sits. This value is still open (see [[shuttle_tf_node]]).

The package's Python dependencies outside ROS (python-socketio, python-dotenv and their helpers) are pinned in [`requirements.txt`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/requirements.txt). NumPy, SciPy, scikit-learn, Open3D and Lanelet2 come through rosdep from `package.xml`.

## 5. Tests

The package has the three standard ament linters (flake8, pep257, copyright) and no unit tests yet.

<details>
<summary>The 3 linter tests</summary>

| Test | Checks |
|---|---|
| `test_flake8.py` | Code style |
| `test_pep257.py` | Docstring style |
| `test_copyright.py` | License header. Skipped until the source files carry a license header |

</details>

```bash
pip3 install -r src/nift_sensor/requirements.txt
colcon build --packages-select nift_sensor
colcon test --packages-select nift_sensor && colcon test-result --verbose
```

CI runs the same build and tests for every package on each push.
