# nift_waypoint

> Plans the shuttle's path. It finds a route on a Lanelet2 HD map from the shuttle to a goal and publishes it as a smooth path for the controller. Code: [`nift_waypoint/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_waypoint)

## Role in the stack

```mermaid
flowchart LR
    subgraph sensing["nift_sensor"]
        beacon["beacon_node"]
        tfn["shuttle_tf_node"]
    end
    subgraph planning["nift_waypoint"]
        wp["waypoint_node"]
    end
    subgraph control["nift_control"]
        ctrl["trajectory_controller"]
    end
    ui["RViz or web dashboard"]
    beacon -->|"/gnss/fix"| wp
    tfn -.->|"TF map → base_link"| wp
    ui -->|"/goal_pose"| wp
    wp -->|"/planned_path"| ctrl
    wp -->|"markers"| ui
    beacon -->|"/gnss/fix"| tfn
```

The package sits between sensing and control. [[beacon_node]] reports where the shuttle is, and [[shuttle_tf_node]] turns that into the `map → base_link` transform. An operator picks a goal in RViz or the web dashboard. `waypoint_node` plans a path from the shuttle to the goal once, and the trajectory controller in `nift_control` follows it. The controller isn't published in this repository yet.

The package was written by Kane Weng and Chun Ho (Jimmy) Wang.

## Nodes

- [[waypoint_node]] plans a lane-following path to each goal, with a direct curve as the fallback when the goal is off the map.

The node keeps ROS code in one file and puts the maths in small helper modules, most of them free of ROS and Lanelet2.

```mermaid
flowchart TD
    node["waypoint_node.py<br/>ROS callbacks, pipeline"] --> planner["lanelet_planner.py<br/>route, centerlines, A* (unused)"]
    node --> traj["trajectory.py<br/>entry, exit and direct curves"]
    node --> coord["coord_transform.py<br/>Lanelet2 x, y ↔ map frame"]
    node --> viz["visualizer.py<br/>RViz markers"]
    planner --> poly["polyline.py<br/>project and trim centerlines"]
    planner --> geo["geometry.py<br/>Bezier, radius, thinning"]
    traj --> geo
    poly --> geo
```

| Module | What it holds |
|---|---|
| [`waypoint_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py) | The node, its parameters, callbacks and the planning pipeline |
| [`utils/lanelet_planner.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/lanelet_planner.py) | `LaneletPlanner`. Calls Lanelet2's router and joins the route's centerlines. Also holds an A\* search with a turning radius check that the node doesn't call yet |
| [`utils/trajectory.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/trajectory.py) | The entry, exit and direct Bezier curves |
| [`utils/geometry.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/geometry.py) | Cubic Bezier sampling, three-point radius, yaw from a quaternion, thinning. No ROS or Lanelet2 |
| [`utils/polyline.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/polyline.py) | Projects a point onto a polyline and cuts the polyline there |
| [`utils/coord_transform.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/coord_transform.py) | Converts between Lanelet2's projected coordinates and the `map` frame |
| [`utils/visualizer.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/visualizer.py) | Builds the map, route and start and goal markers for RViz |

## Launch files

The package has no launch file of its own. On the shuttle, the system bringup in [[nift_bringup]] starts `waypoint_node` with the shuttle's map and map origin. That launch file isn't published yet. To run the node alone, use `ros2 run` as shown on [waypoint_node](waypoint_node#running-and-testing).

## Configuration

```mermaid
flowchart LR
    yaml["config/waypoint_params.yaml"] -->|"ROS parameters"| wp["waypoint_node"]
    cfg["nift_bringup<br/>shuttle_config.py"] -->|"wheel_base<br/>max_steering_angle"| wp
    osm[("Lanelet2 .osm map")] -->|"map_file"| wp
```

[`config/waypoint_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/config/waypoint_params.yaml) feeds `waypoint_node`. It installs to `share/nift_waypoint/config/`. [The node page](waypoint_node#configuration) shows which pipeline stage each parameter acts on.

Two shared values come from `shuttle_config.py` in [[nift_bringup]], the wheelbase (2.082 m) and the maximum steering angle (0.2618 rad, about 15°). The node turns them into the shuttle's minimum turning radius, about 7.8 m. Only the A\* search uses that radius so far.

> [!IMPORTANT]
> The map is not part of this repository. `map_file` is empty in the YAML and must be set at launch. Any Lanelet2 map works. Lanelet2's own example map, installed by the `lanelet2` packages, is enough to try the node.

The defaults for `map_origin_lat` and `map_origin_lon` point at the Mcity test track, where the shuttle drives. They must match the origin that [[shuttle_tf_node]] uses, or the path and the shuttle's pose won't line up.

The package depends on Lanelet2 from apt (`ros-humble-lanelet2`), `tf2_ros`, `diagnostic_updater` and [[nift_bringup]]. `rosdep install` picks them up from `package.xml`.

## Tests

The tests are the standard ROS 2 linters. `test_flake8.py` checks code style and `test_pep257.py` checks docstrings. `test_copyright.py` is skipped, because the source files have no copyright header. There are no unit tests of the planning code yet.

```bash
colcon build --packages-select nift_waypoint
colcon test --packages-select nift_waypoint
colcon test-result --verbose
```

[waypoint_node](waypoint_node#running-and-testing) has a hands-on test on Lanelet2's example map.
