# nift_waypoint

> Plans the shuttle's path. It finds a route on a Lanelet2 HD map from the shuttle to a goal and publishes it as a smooth path for the controller. Code: [`nift_waypoint/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_waypoint)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_waypoint-role-dark.svg">
  <img alt="waypoint_node plans between sensing and control" src="images/diagrams/nift_waypoint-role-light.svg">
</picture>

The package sits between sensing and control. [[beacon_node]] reports where the shuttle is, and [[shuttle_tf_node]] turns that into the `map → base_link` transform. An operator picks a goal in RViz or the web dashboard. `waypoint_node` plans a path from the shuttle to the goal once, and [[trajectory_controller]] in [[nift_control]] follows it. The node also sends markers back to RViz, so the operator sees the map and the route.

The package was written by Kane Weng and Chun Ho (Jimmy) Wang.

## 2. Nodes

- [[waypoint_node]] plans a lane-following path to each goal, with a direct curve as the fallback when the goal is off the map.

The node keeps ROS code in one file and puts the maths in small helper modules, most of them free of ROS and Lanelet2. Each arrow points from a module to a module it calls.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_waypoint-modules-dark.svg">
  <img alt="Which module of waypoint_node calls which" src="images/diagrams/nift_waypoint-modules-light.svg">
</picture>

<details>
<summary>What each of the 7 modules holds</summary>

| Module | What it holds |
|---|---|
| [`waypoint_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py) | The node, its parameters, callbacks and the planning pipeline |
| [`utils/lanelet_planner.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/lanelet_planner.py) | `LaneletPlanner`. Calls Lanelet2's router, joins the route's centerlines with an S-curve at each lane change, and finds the path's tightest curve. Also holds an A\* search with a turning radius check that the node doesn't call |
| [`utils/trajectory.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/trajectory.py) | The entry, exit and direct Bezier curves |
| [`utils/geometry.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/geometry.py) | Cubic Bezier sampling, three-point radius, yaw from a quaternion, thinning. No ROS or Lanelet2 |
| [`utils/polyline.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/polyline.py) | Projects a point onto a polyline, cuts the polyline there, and finds points by distance along it |
| [`utils/coord_transform.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/coord_transform.py) | Converts between Lanelet2's projected coordinates and the `map` frame |
| [`utils/visualizer.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/visualizer.py) | Builds the map, route and start and goal markers for RViz |

</details>

## 3. Launch files

The package has no launch file of its own. The system bringup in [[nift_bringup]] starts `waypoint_node` with a map from the installed `maps/` folder (its `map_file` launch argument) and the map origin. To run the node alone, use `ros2 run` as shown on [waypoint_node](waypoint_node#6-running-and-testing).

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_waypoint-config-dark.svg">
  <img alt="waypoint_node reads a parameter file, the shuttle constants and a map" src="images/diagrams/nift_waypoint-config-light.svg">
</picture>

[`config/waypoint_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/config/waypoint_params.yaml) feeds `waypoint_node`. It installs to `share/nift_waypoint/config/`. [The node page](waypoint_node#4-configuration) shows which pipeline stage each parameter acts on.

Shared values come from [[nift_common]]. `ShuttleConfig` gives the shuttle's minimum turning radius, about 7.77 m from the wheelbase (2.082 m) and the maximum steering angle (about 15°). The node warns when a planned path bends tighter than that, and lane change S-curves aim for it with a 10% margin. It also gives `base_link_height`, so the RViz markers lie on the road. `site.py` gives the default map origin, `map_origin_lat` and `map_origin_lon`, at the test track where the shuttle drives. The origin must match the one [[shuttle_tf_node]] uses, or the path and the shuttle's pose won't line up. Both read the same file, so they agree unless a launch file overrides one of them.

The repository's [`maps/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/maps) folder holds one map, `lanelet2_odr2024.osm`, with 507 lanelets. We generated it from the 2024 OpenDRIVE road description of the public digital twin of the test track ([mcity/mcity-digital-twin](https://github.com/mcity/mcity-digital-twin)). It is MIT licensed, and its notice is in [`maps/README.md`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/maps/README.md). `setup.py` installs every `maps/lanelet2*.osm` into `share/nift_waypoint/maps/`. The bringup uses this map by default, on the shuttle and in simulation.

> [!IMPORTANT]
> `map_file` is empty in the YAML and has no default in the node, so it must be set at launch. The node can't know which map fits the run, so the launch file picks it ([[nift_bringup]] defaults to `lanelet2_odr2024.osm`). Any Lanelet2 map works, for example Lanelet2's own example map, installed by the `lanelet2` packages.

The package depends on Lanelet2 from apt (`ros-humble-lanelet2`), `tf2_ros`, `diagnostic_updater` and [[nift_common]]. `rosdep install` picks them up from `package.xml`.

## 5. Tests

`test_flake8.py` checks code style and `test_pep257.py` checks docstrings. `test_copyright.py` is skipped, because the source files have no copyright header. `test_waypoint_planning.py` plans on Lanelet2's example map, from the `lanelet2_maps` package. It checks that a lane change gives a smooth path where joining end to start turned back twice, that a route without a lane change gives the same path as before, that a manual start holds against nearby GNSS fixes but not against a far one, and that a path tighter than the shuttle can turn gets the warning.

```bash
colcon build --packages-select nift_waypoint
colcon test --packages-select nift_waypoint
colcon test-result --verbose
```

[waypoint_node](waypoint_node#6-running-and-testing) has a hands-on test on Lanelet2's example map.
