# waypoint_node

> Turns a goal pose into a smooth path on the Lanelet2 road map and publishes it for the controller. Package: [[nift_waypoint]]. Code: [`waypoint_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py)

## 1. Functionality

The controller follows a list of points. Someone has to turn "drive over there" into that list. `waypoint_node` does this. It loads an HD map of the roads, keeps track of where the shuttle is on that map, and waits for a goal. When a goal arrives it finds a route along the lanes from the shuttle to the goal. Then it joins the shuttle and the goal to that route with short curves, so the path starts where the shuttle is and ends where the goal is. The result goes out once as a `nav_msgs/Path` in the `map` frame.

Goals often sit off the road, for example in a parking spot. Then the node skips the map and sends one direct curve from the shuttle to the goal.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-interfaces-dark.svg">
  <img alt="waypoint_node takes a pose, a goal and a map and publishes a path" src="images/diagrams/waypoint_node-interfaces-light.svg">
</picture>

The start comes from [[beacon_node]] as a GNSS fix, the heading from the `map → base_link` transform, and the goal from an operator in RViz or the web dashboard. The map is a file read once at startup. Only `/planned_path` drives the shuttle. It is transient local, so a late subscriber still gets the latest path, and an empty path means stop. The rest is RViz markers and diagnostics for people.

<details>
<summary>All 10 inputs and outputs</summary>

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `/gnss/fix` (`fix_topic`) | `sensor_msgs/NavSatFix` | 50 Hz from [[beacon_node]] | Start position. Each fix is projected onto the map and snapped to the nearest lanelet |
| in | TF `map → base_link` | `tf2` | read once per goal | Heading, from [[shuttle_tf_node]] (or [[localization_node]] in its `ekf` mode), in simulation too (see [Where the heading comes from](#35-where-the-heading-comes-from)) |
| in | `/goal_pose` | `geometry_msgs/PoseStamped` | on demand | Goal, from RViz "2D Goal Pose" or the web dashboard. Only the position is used |
| in | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | on demand | Manual start, from RViz "2D Pose Estimate". It holds while GNSS fixes stay within `manual_start_max_offset_m` of it |
| in | `/force_offroad` | `std_msgs/Bool` | on demand | `true` makes every later goal use the direct curve |
| out | `/planned_path` | `nav_msgs/Path` | once per goal | The path for the controller, in `map`. Transient local, depth 1. An empty path means stop |
| out | `/lanelet_map_markers` | `visualization_msgs/MarkerArray` | every `map_publish_period_s` | Left and right borders of every lanelet, as grey lines. Like all markers, drawn at road level, `base_link_height` below the `map` origin |
| out | `/navigation_waypoints` | `visualization_msgs/MarkerArray` | once per goal | The route in yellow with blue nodes, the entry curve in orange and the exit curve in purple, before thinning |
| out | `/start_goal_markers` | `visualization_msgs/MarkerArray` | on every start update | Start as a green sphere and goal as a red sphere |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Status `Lanelet2 Router`, hardware ID `nav_stack`. WARN while the last path is tighter than the shuttle can turn |

</details>

## 3. Design

### 3.1 The planning pipeline

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-pipeline-dark.svg">
  <img alt="Each goal is routed on the map, or joined by one direct curve when off the map" src="images/diagrams/waypoint_node-pipeline-light.svg">
</picture>

Every new goal runs through this pipeline once, in [`_handle_goal`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py) and [`plan_and_publish`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py).

1. **Start known?** Without a start the node keeps the goal and plans as soon as a start arrives (see [Start and goal state](#34-start-and-goal-state)).
2. **Offroad?** Lanelet2's `findNearest` snaps the goal to the closest lanelet. If `/force_offroad` is on, or the goal is more than 15 m from that lanelet, the node skips the map and builds one direct Bezier curve from the shuttle to the goal.
3. **Route.** Otherwise the routing graph finds the shortest chain of lanelets from the start to the goal. If no route exists, the node falls back to the direct curve.
4. **Join and thin.** The route's centerlines are joined, with a short curve at each end (next section). The node keeps every 5th point plus the last.
5. **Check and publish.** The node warns if the path bends tighter than the shuttle can turn ([Turning radius check](#37-turning-radius-check)). The points go out on `/planned_path` in the `map` frame. If fewer than 2 points remain, which only happens when the goal sits on the start, the path is empty.

### 3.2 Building the path from three parts

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-parts-dark.svg">
  <img alt="The path is an entry curve, the route and an exit curve" src="images/diagrams/waypoint_node-parts-light.svg">
</picture>

The entry curve leaves the shuttle along its heading and meets the first centerline point along the lane. The exit curve leaves the last centerline point along the lane and ends at the goal. The first and last centerlines are cut where the start and the goal project onto them. The code is in [`trajectory.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/trajectory.py) and [`build_path_points_abs`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/lanelet_planner.py).

Each curve is a cubic Bezier with 8 steps, and both handles are 0.7 times the distance between its ends. A curve shorter than 0.5 m is skipped, because the shuttle is then already on the route. [[Bezier Path Smoothing]] explains the curve and what the handles do to the turning radius.

> [!NOTE]
> The thinning runs over the whole path, curves included. With the defaults an 8-step curve keeps only 1 or 2 of its points. The RViz markers on `/navigation_waypoints` show the full curves, so they look smoother than the published path. The direct curve skips the thinning.

<details>
<summary>Start and goal on the same lanelet</summary>

When the start and the goal are on the same lanelet, the centerline is cut between both projections ([`trim_polyline_between_points`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/polyline.py)). If the goal then lies behind the start, the node logs a warning and uses the straight segment between the two projections.

</details>

<details>
<summary>Lane changes get an S-curve across</summary>

Lanelet2's shortest path can step sideways to the lanelet beside the current one (see [[Lanelet2 Routing]]). Joining those two centerlines end to start would send the path back to the start of the neighbouring lanelet. On the example map that gave two hairpins of about 177°. So [`build_path_points_abs`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/lanelet_planner.py) checks each step with the routing graph (`following(lanelet, False)` lists the successors only). Side by side lanelets form a group, several lanes at once included. The path keeps to the first lane up to the middle of the group and continues from the middle of the last one.

A cubic Bezier S-curve joins the two. It leaves the old lane 10 m before that middle and joins the new lane 10 m after it, along the lane at both ends, with handles of a third of the distance and a point every metre. If it bends tighter than the planning radius (7.77 m × 1.10 = 8.55 m), it is tried with 15, 20 and 30 m each way. The route limits the room. The first run can give all of its length, and a run between two lane changes gives half to each. So a lane change close to the start, the goal or another lane change gets a shorter and tighter curve, which the turning radius check then reports. A route without a lane change gives the same path as before.

</details>

### 3.3 One goal request, in order

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-goal-dark.svg">
  <img alt="One goal request, from /goal_pose to /planned_path" src="images/diagrams/waypoint_node-goal-light.svg">
</picture>

All of this runs inside the `/goal_pose` callback, so the node handles no other message until the path is out. The first step reads the latest heading from TF (next sections). `LaneletPlanner` asks the routing graph for `getRoute` with cost 0, which is distance, and then for `shortestPath` (see [[Lanelet2 Routing]]).

The path is not replanned while the shuttle drives. A new path appears only when a new goal arrives, or when a pending goal finally gets a start.

### 3.4 Start and goal state

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-state-dark.svg">
  <img alt="Start and goal state of waypoint_node" src="images/diagrams/waypoint_node-state-light.svg">
</picture>

A goal that arrives before any start waits in `GoalPending`, and the first start that snaps to a lanelet triggers the plan. Two inputs can set the start.

- **GNSS fix.** The usual source, on the shuttle and in simulation. Every fix moves the start, at 50 Hz. The fix is the front antenna's position.
- **`/initialpose`.** A manual start from RViz. It holds while GNSS fixes stay within 5 m of it (`manual_start_max_offset_m`). A farther fix replaces it.

In `Localized`, new fixes keep moving the start but don't trigger a new plan. Only a new goal does.

### 3.5 Where the heading comes from

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-heading-dark.svg">
  <img alt="Each goal refreshes the heading from TF before planning" src="images/diagrams/waypoint_node-heading-light.svg">
</picture>

The heading only matters for the curves that leave the start. The node reads it in one place, [`_refresh_heading_from_tf`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py), at the start of every plan. It takes the yaw of the latest `map → base_link` transform, which [[shuttle_tf_node]] builds from the two GNSS antennas. The simulation feeds emulated GNSS through the same node, so GNSS noise and dropouts reach the planner as on the shuttle.

If the transform is missing, the node logs a warning and plans with the last heading it read, or east if it never had one.

### 3.6 Coordinates

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-coordinates-dark.svg">
  <img alt="GNSS, map and goal coordinates all meet in Lanelet2 x, y" src="images/diagrams/waypoint_node-coordinates-light.svg">
</picture>

The map file and the GNSS fix are both in latitude and longitude. A `UtmProjector` built from `map_origin_lat` and `map_origin_lon` turns both into metres around that origin, which is (0, 0) in `map`. Goals and initial poses from RViz take the way back. Their frame is not checked, and both are read as `map` coordinates.

> [!IMPORTANT]
> `map_origin_lat` and `map_origin_lon` must match the origin that [[shuttle_tf_node]] uses for `map`. Otherwise the planned path and the shuttle's TF pose are offset from each other by the difference.

<details>
<summary>Why <code>CoordTransform</code> changes nothing today</summary>

Lanelet2's projector already returns metres relative to the origin. [`CoordTransform`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/coord_transform.py) still subtracts the projected origin and an optional display offset. Both are zero today, so its conversions don't change the numbers. They are kept so a later shift between the map and the display frame needs no change in the node.

</details>

### 3.7 Turning radius check

Before publishing, the node measures the path's tightest curve. Below the shuttle's 7.77 m full lock radius it warns, in the log and the diagnostics, and publishes the path anyway.

<details>
<summary>How it measures, and why it doesn't replan</summary>

[`_check_turn_radius`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py) runs on every path it publishes, the direct curve included. It takes the full path before thinning and calls [`LaneletPlanner.tightest_curve`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/utils/lanelet_planner.py), which fits a circle through every three points `curvature_check_point_step` apart (see [[Bezier Path Smoothing]]). Three points in a line that turn straight back count as radius 0. The radius and the limit show in the diagnostics as `Tightest Curve` and `Shuttle Turn Radius`.

The helper class also has an A\* search, `search_alternative_feasible_path`, that rejects routes tighter than the limit. The node doesn't call it. On our map it finds no route at all for five of the nine simulation test routes, because their corners are tighter than the shuttle can turn (route 11 has a 2 m corner). The node would then fall back to the direct curve, which ignores the roads. A warning on the real route is the safer choice.

</details>

## 4. Configuration

The parameters come from [`config/waypoint_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/config/waypoint_params.yaml).

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/waypoint_node-config-dark.svg">
  <img alt="The pipeline stage each parameter acts on" src="images/diagrams/waypoint_node-config-light.svg">
</picture>

<sub>Each parameter sits above the pipeline stage it acts on.</sub>

`map_*` stands for `map_file`, `map_origin_lat` and `map_origin_lon`. `map_file` is required and empty by default, so it must be set at launch. The system bringup in [[nift_bringup]] passes a map from the repository's `maps/` folder, by default `lanelet2_odr2024.osm`. The diagram leaves out `manual_start_max_offset_m` and the turning radius and A\* parameters.

<details>
<summary>All 15 parameters</summary>

**Map and inputs**

| Parameter | Default | Meaning |
|---|---|---|
| `map_file` | `""` | Path to the Lanelet2 `.osm` map. Required. The node exits if it is empty |
| `map_origin_lat` | `42.3005` | Latitude of the `map` origin. The default is `MAP_ORIGIN_LAT` in [[nift_common]] `site.py`, at the test track. The YAML leaves it out, and the system bringup passes its own launch argument |
| `map_origin_lon` | `-83.6987` | Longitude of the `map` origin, from `MAP_ORIGIN_LON` the same way |
| `fix_topic` | `/gnss/fix` | GNSS topic for the start |
| `manual_start_max_offset_m` | `5.0` | A manual start from `/initialpose` holds while GNSS fixes stay within this distance of it. A fix farther away replaces it |

**Offroad check, curves and thinning**

| Parameter | Default | Meaning |
|---|---|---|
| `offroad_distance_threshold_m` | `15.0` | A goal farther than this from the nearest lanelet gets the direct curve |
| `bridge_bezier_pts` | `8` | Steps in each Bezier curve, the direct curve included, so a curve has this many points plus one. Clamped to at least 4 |
| `path_downsample_stride` | `5` | Keep every Nth point of the joined path, plus the last. Clamped to at least 1, where 1 keeps every point |
| `map_publish_period_s` | `1.0` | Period of the `/lanelet_map_markers` republish, in seconds |

**Turning radius and the A\* search**

| Parameter | Default | Meaning |
|---|---|---|
| `planning_min_turn_radius_margin` | `1.10` | Factor on the shuttle's minimum turning radius. Lane change S-curves aim for the result, and the A\* search would use it |
| `curvature_check_point_step` | `3` | Index spacing of the three points used to estimate a radius, in the turning radius check and for the S-curves |
| `relaxed_turn_radius_margin` | `0.85` | A looser factor. Read, but used nowhere |
| `max_candidate_routes` | `40` | A\* search only (not called). Complete routes to test before giving up |
| `max_search_expansions` | `3000` | A\* search only (not called). Search steps before giving up |
| `allow_lane_changes_in_search` | `false` | A\* search only (not called). Whether the search may step to a side lane |

The shuttle's minimum turning radius comes from `ShuttleConfig.min_turn_radius` in [[nift_common]], computed from the wheelbase (2.082 m) and the maximum steering angle (about 15°) as $`R_{min} = L / \tan\delta_{max} \approx 7.77`$ m. The turning radius check compares the path with this radius. The node multiplies it by `planning_min_turn_radius_margin` to get 8.55 m, which the lane change S-curves aim for. The node refuses to start if the steering angle is close to zero, since the radius would then be infinite.

</details>

## 5. Failure modes and health

The node exits at startup if the map can't be read. After that it never stops on bad input. When the GNSS fix stops it keeps the last start, since it has no staleness check. When no route exists it falls back to the direct curve without a log line.

<details>
<summary>All 12 failure cases</summary>

| Situation | What the node does | What you see |
|---|---|---|
| `map_file` empty | Logs an error and raises at startup | The node exits |
| Map file missing or unreadable | The Lanelet2 loader raises at startup | The node exits |
| Map loads but has no lanelets | Can't snap anything | Diagnostics `ERROR` "Lanelet2 Map is EMPTY or failed to load!" |
| No start yet | Keeps the goal and plans once a start arrives | Diagnostics `WARN` "Waiting for valid start location..." |
| GNSS fix stops | Keeps the last start. A new goal is planned from there | Nothing. The node has no staleness check |
| TF `map → base_link` missing when a goal arrives | Plans with the last known heading, east if there was none | Warning "No map -> base_link transform: planning with the last known heading" |
| Goal far off the map, or `/force_offroad` on | Publishes the direct Bezier curve | A single orange curve in RViz |
| Router finds no route | Publishes the direct Bezier curve | Same as above, with no log line |
| Goal behind the start on the same lanelet | Uses the straight segment between the two projections | Warning "Goal projects behind start on the same lanelet" |
| Path tighter than the shuttle can turn | Publishes it anyway | Warning "Planned path has a curve of ... m radius near map (x, y)", diagnostics `WARN` |
| GNSS fix more than `manual_start_max_offset_m` from a manual start | The fix becomes the start again | Warning "GNSS fix is ... m from the manual start" |
| Goal on the start | Publishes an empty path | The controller stops |

</details>

> [!TIP]
> A path that ignores the roads usually means the offroad fallback fired. Check `Force Offroad Enabled` in the diagnostics, then check whether the goal is more than 15 m from a lane.

The diagnostics status `Lanelet2 Router` also reports `Map File`, `GNSS Fix Count`, `Force Offroad Enabled`, `Start Source` and the tightest curve ([`_diagnostics_callback`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/nift_waypoint/waypoint_node.py)). `OK` means a map is loaded, the start is on a lanelet, and the last path is within the turning radius.

### 5.1 Known limitations

> [!WARNING]
> **The turning radius is only checked.** A tighter path is still published with a warning, and the shuttle then drives a wider line or stalls. Bezier curves and some map corners are that tight (see [[Bezier Path Smoothing]]).

> [!NOTE]
> **The start is the front antenna, not the shuttle's centre.** `/gnss/fix` is the front antenna's position, about 1 m ahead of `base_link`, so the entry curve starts slightly ahead of the shuttle.

> [!NOTE]
> **Lane changes cross mid-lanelet**, whatever the markings say. Near the start, the goal or another lane change the S-curve gets tighter.

> [!NOTE]
> **Poses carry no orientation.** Every pose in `/planned_path` has the identity orientation, so a consumer works out the direction of travel from consecutive points. The goal's orientation is ignored too.

## 6. Running and testing

The node needs a map. Lanelet2's own example map (part of Karlsruhe, installed with the `lanelet2` packages) works without any shuttle data.

```bash
MAP=$(ros2 pkg prefix lanelet2_maps)/share/lanelet2_maps/res/mapping_example.osm
ros2 run nift_waypoint waypoint_node --ros-args \
  -p map_file:=$MAP -p map_origin_lat:=49.0 -p map_origin_lon:=8.4
```

In RViz, set the fixed frame to `map`, add the three marker arrays and `/planned_path`, then place a start with "2D Pose Estimate" and a goal with "2D Goal Pose".

<details>
<summary>The same test from the command line</summary>

Start an echo first, then send a start and a goal.

```bash
# terminal 2
ros2 topic echo /planned_path

# terminal 3
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 1139.1, y: 535.3}}}}"
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1117.1, y: 592.4}}}"
```

On the example map this goal is about 60 m away, around a 90° bend. We got a 9-lanelet route and a 72 m path whose ends match the start and the goal. With no TF running, the node warns that it has no `map → base_link` transform and plans with east as the heading. To see the fallback, send `ros2 topic pub --once /force_offroad std_msgs/msg/Bool "{data: true}"` and the same goal again. The path becomes one direct curve.

</details>

<details>
<summary>The packaged map and the shipped parameter file</summary>

To load the map that ships with the package instead, leave out the origin, so the default from [[nift_common]] applies.

```bash
ros2 run nift_waypoint waypoint_node --ros-args \
  -p map_file:=$(ros2 pkg prefix nift_waypoint)/share/nift_waypoint/maps/lanelet2_odr2024.osm
```

To start from the shipped defaults, add `--params-file $(ros2 pkg prefix nift_waypoint)/share/nift_waypoint/config/waypoint_params.yaml` before the `-p` overrides. The file's `map_file` is empty, so `-p map_file:=...` is still needed.

</details>

Besides the ROS 2 linters, `test_waypoint_planning.py` plans on the example map (a lane change, this route, the manual start, the turning radius warning). See [[nift_waypoint]] for how to run them.

## 7. Background

- [[Lanelet2 Routing]] explains lanelets, the routing graph, shortest paths and the map projection.
- [[Bezier Path Smoothing]] explains cubic Bezier curves, handle length, curvature and thinning.
- [[Coordinate Frames and TF2]] explains the `map` frame and the `map → base_link` transform.
- [[GNSS RTK]] explains where the fix on `/gnss/fix` comes from.
