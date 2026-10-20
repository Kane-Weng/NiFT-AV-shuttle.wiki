# waypoint_node

> Turns a goal pose into a smooth path on the Lanelet2 road map and publishes it for the controller. Package: [[nift_waypoint]]. Code: [`waypoint_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py)

## Functionality

The controller follows a list of points. Someone has to turn "drive over there" into that list. `waypoint_node` does this. It loads an HD map of the roads, keeps track of where the shuttle is on that map, and waits for a goal. When a goal arrives it finds a route along the lanes from the shuttle to the goal. Then it joins the shuttle and the goal to that route with short curves, so the path starts where the shuttle is and ends where the goal is. The result goes out once as a `nav_msgs/Path` in the `map` frame.

Goals often sit off the road, for example in a parking spot or a garage. If the goal is far from every lane, or no route exists, the node skips the map and sends one direct curve from the shuttle to the goal instead.

## Interfaces

```mermaid
flowchart LR
    beacon["beacon_node"] -->|"/gnss/fix"| wp["waypoint_node"]
    tfn["shuttle_tf_node"] -.->|"TF map → base_link"| wp
    carla["CARLA bridge<br/>(simulation only)"] -->|"/ackermann_like_controller/odom"| wp
    ui["RViz, web dashboard<br/>or command line"] -->|"/goal_pose<br/>/initialpose<br/>/force_offroad"| wp
    osm[("Lanelet2 map<br/>.osm file")] -.->|"map_file"| wp
    wp -->|"/planned_path<br/>(latched)"| ctrl["trajectory_controller"]
    wp -->|"/lanelet_map_markers<br/>/navigation_waypoints<br/>/start_goal_markers"| rviz["RViz"]
    wp -->|"/diagnostics"| diag["diagnostics tools"]
```

The node has three kinds of input. The shuttle's position comes from [[beacon_node]] as a GNSS fix, and its heading can come from the TF tree that [[shuttle_tf_node]] publishes. The goal and a few manual controls come from an operator. The map is a file read once at startup. The only output that drives the shuttle is `/planned_path`. The rest is for people, as RViz markers and a diagnostics status.

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `/gnss/fix` (`fix_topic`) | `sensor_msgs/NavSatFix` | 50 Hz from [[beacon_node]] | Start position. Each fix is projected onto the map and snapped to the nearest lanelet |
| in | `/ackermann_like_controller/odom` (`odom_topic`) | `nav_msgs/Odometry` | sim only | Heading, and a start position before the first fix. Only the CARLA bridge publishes it. The name dates from an earlier simulator |
| in | TF `map → base_link` | `tf2` | one per fix, from [[shuttle_tf_node]] | Heading, read only when an odometry message arrives (see [Where the heading comes from](#where-the-heading-comes-from)) |
| in | `/goal_pose` | `geometry_msgs/PoseStamped` | on demand | Goal, from RViz "2D Goal Pose" or the web dashboard. Only the position is used |
| in | `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | on demand | Manual start, from RViz "2D Pose Estimate". The next GNSS fix replaces it |
| in | `/force_offroad` | `std_msgs/Bool` | on demand | `true` makes every later goal use the direct curve |
| out | `/planned_path` | `nav_msgs/Path` | once per goal | The path for the controller, in `map`. Transient local, depth 1, so a late subscriber still gets the latest path. An empty path means stop |
| out | `/lanelet_map_markers` | `visualization_msgs/MarkerArray` | every `map_publish_period_s` | Left and right borders of every lanelet, as grey lines |
| out | `/navigation_waypoints` | `visualization_msgs/MarkerArray` | once per goal | The route in yellow with blue nodes, the entry curve in orange and the exit curve in purple, before thinning |
| out | `/start_goal_markers` | `visualization_msgs/MarkerArray` | on every start update | Start as a green sphere and goal as a red sphere |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Status `Lanelet2 Router`, hardware ID `nav_stack` |

## Design

### The planning pipeline

```mermaid
flowchart TD
    goal["/goal_pose arrives"] --> known{"start lanelet<br/>known?"}
    known -->|no| pend["keep the goal as pending"]
    known -->|yes| snap["snap goal to the<br/>nearest lanelet"]
    snap --> far{"force_offroad, or goal farther than<br/>offroad_distance_threshold_m<br/>from that lanelet?"}
    far -->|yes| off["direct Bezier curve<br/>start → goal"]
    far -->|no| route["Lanelet2 route<br/>getRoute + shortestPath"]
    route -->|no route| off
    route -->|lanelets| center["join the centerlines,<br/>trim at start and goal"]
    center --> legs["add entry and exit<br/>Bezier curves"]
    legs --> thin["keep every Nth point"]
    thin --> enough{"2 or more<br/>points?"}
    off --> enough
    enough -->|yes| pub["publish /planned_path"]
    enough -->|no| empty["publish an empty path<br/>(controller stops)"]
```

Every new goal runs through this pipeline once ([`_handle_goal`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L355-L402) and [`plan_and_publish`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L404-L461)).

1. **Wait for a start.** Without a start lanelet the node can't plan. It stores the goal and plans as soon as a start arrives (see the next diagram).
2. **Snap the goal.** Lanelet2's `findNearest` returns the lanelet closest to the goal and the distance to it. The distance is 0 when the goal lies inside a lanelet.
3. **Offroad check.** If `/force_offroad` is on, or the goal is more than `offroad_distance_threshold_m` (15 m) from the nearest lanelet, the map is skipped. The node builds one cubic Bezier curve that leaves the start along the shuttle's heading and arrives at the goal pointing straight away from the start.
4. **Route.** Otherwise the routing graph finds the shortest chain of lanelets from the start lanelet to the goal lanelet. When both are the same lanelet the route is just that lanelet. If no route exists, the node falls back to the direct curve of step 3.
5. **Centerlines.** The centerlines of the route's lanelets are joined in order. The first is cut where the start projects onto it and the last where the goal projects onto it ([`build_path_points_abs`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/lanelet_planner.py#L127-L149)).
6. **Entry and exit curves.** Short Bezier curves join the shuttle to the first centerline point and the last centerline point to the goal (next section).
7. **Thinning.** The joined path keeps every `path_downsample_stride`-th point, plus the last point.
8. **Publish.** The points are converted to the `map` frame and published. If fewer than 2 points remain, which only happens when the goal sits on the start, the node publishes an empty path instead.

> [!NOTE]
> The direct curve of step 3 skips the thinning. It is published with all its `bridge_bezier_pts + 1` points.

### Building the path from three parts

```mermaid
flowchart LR
    s(("start")) --> entry["entry curve<br/>Bezier, skipped if < 0.5 m"]
    entry --> first["first lanelet<br/>cut at the start's projection"]
    first --> mid["middle lanelets<br/>full centerlines"]
    mid --> last["last lanelet<br/>cut at the goal's projection"]
    last --> exit["exit curve<br/>Bezier, skipped if < 0.5 m"]
    exit --> g(("goal"))
```

The shuttle is rarely exactly on a centerline, and the goal often isn't either. The three parts handle that ([`trajectory.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/trajectory.py#L19-L83)).

- **Entry curve.** It starts at the shuttle, pointing along the shuttle's heading. It ends at the first centerline point, pointing along the lane. Its last point is dropped so the join has no duplicate.
- **Route.** The centerline points from step 5 above.
- **Exit curve.** It starts at the last centerline point, pointing along the lane. It ends at the goal, pointing along the straight line from the curve's start to the goal. Its first point is dropped for the same reason.

Each curve is a cubic Bezier with `bridge_bezier_pts` equal steps (8 by default). Both handles are 0.7 times the straight distance between the curve's ends ([`cubic_bezier_pts`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/geometry.py#L88-L124)). A curve whose ends are less than 0.5 m apart is skipped, because the shuttle is then already on the route. [[Bezier Path Smoothing]] explains the curve, the handles and what they do to the turning radius.

> [!NOTE]
> The thinning in step 7 runs over the whole joined path, curves included. With the defaults, an 8-step curve keeps only 1 or 2 of its points. The RViz markers on `/navigation_waypoints` show the full curves, so they look smoother than the published path.

Two smaller cases are handled inside the centerline step. When the start and the goal are on the same lanelet, the centerline is cut between both projections ([`trim_polyline_between_points`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/polyline.py#L101-L119)). If the goal then lies behind the start, the node logs a warning and uses the straight segment between the two projections.

### One goal request, in order

```mermaid
sequenceDiagram
    participant U as RViz or dashboard
    participant N as waypoint_node
    participant P as LaneletPlanner
    participant G as Lanelet2 RoutingGraph
    participant T as trajectory helpers
    participant C as trajectory_controller
    U->>N: /goal_pose
    N->>N: findNearest(goal), offroad check
    N->>P: find_feasible_lanelet_path(start, goal)
    P->>G: getRoute(start, goal, cost 0)
    G-->>P: Route
    P->>G: route.shortestPath()
    G-->>P: lanelets
    P-->>N: lanelets
    N->>P: build_path_points_abs(lanelets, start, goal)
    P-->>N: trimmed centerline points
    N->>T: build_entry_leg_abs, build_exit_leg_abs
    T-->>N: Bezier points
    N->>N: thin, convert to map frame
    N->>C: /planned_path (transient local)
    N->>U: /navigation_waypoints, /start_goal_markers
```

All of this runs inside the `/goal_pose` callback, so the node handles no other message until the path is out. Cost 0 selects the routing graph's first cost, which is distance (see [[Lanelet2 Routing]]). `LaneletPlanner` is a thin wrapper here. Its own A\* search is not part of this sequence (see [Known limitations](#known-limitations)).

The path is not replanned while the shuttle drives. A new path appears only when a new goal arrives, or when a pending goal finally gets a start.

### Start and goal state

```mermaid
stateDiagram-v2
    [*] --> NoStart
    NoStart --> GoalPending: goal arrives
    NoStart --> Localized: fix, odom or initialpose snaps to a lanelet
    GoalPending --> Planning: start snaps to a lanelet
    Localized --> Localized: new fix moves the start
    Localized --> Planning: goal arrives
    Planning --> Localized: path published
```

The node keeps one start and one goal. It starts in `NoStart`. A goal that arrives there is not lost. It waits in `GoalPending`, and the first start that snaps to a lanelet triggers the plan. Three inputs can set the start ([`fix_callback`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L228-L262), [`odom_callback`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L264-L315), [`initial_pose_callback`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L317-L341)).

- **GNSS fix.** The usual source on the shuttle. Every fix moves the start, so it tracks the shuttle at 50 Hz.
- **Odometry.** Sets the start only until the first GNSS fix. After that it only updates the heading.
- **`/initialpose`.** A manual start from RViz. It holds only until the next GNSS fix replaces it.

Once in `Localized`, new fixes keep moving the start, but they don't trigger a new plan. Only a new goal does.

### Where the heading comes from

```mermaid
flowchart TD
    odom["odometry message<br/>arrives"] --> h1["heading = odom yaw"]
    h1 --> fixed{"any GNSS fix<br/>received yet?"}
    fixed -->|yes| tf1{"TF map → base_link<br/>available?"}
    tf1 -->|yes| h2["heading = TF yaw"]
    tf1 -->|no| keep["keep the odom yaw"]
    fixed -->|no| tf2{"TF map → base_link<br/>available?"}
    tf2 -->|yes| s1["start and heading<br/>from TF"]
    tf2 -->|no| s2["start from the<br/>odom pose"]
    none["no odometry topic<br/>(real shuttle)"] --> zero["heading stays 0 rad<br/>(east)"]
```

The heading only matters for the entry curve and the direct curve, which leave the start along it. The node reads it in exactly one place, the odometry callback. With odometry and a GNSS fix, it prefers the yaw of the `map → base_link` transform. Without a fix, the odometry message can also set the start. If no odometry message ever arrives, the heading keeps its initial value of 0, which points east. That is the case on the real shuttle today (see [Known limitations](#known-limitations)).

### Coordinates

```mermaid
flowchart LR
    fix["/gnss/fix<br/>lat, lon"] --> proj["UtmProjector<br/>origin = map_origin_lat, map_origin_lon"]
    osm["map .osm<br/>lat, lon"] --> proj
    proj --> ll["Lanelet2 x, y<br/>metres from the origin"]
    ll --> ct["CoordTransform<br/>to_display_xy"]
    ct --> mapf["map frame<br/>/planned_path, markers"]
    rv["/goal_pose, /initialpose<br/>map frame"] --> back["CoordTransform<br/>display_to_lanelet_xy"]
    back --> ll
```

The map file and the GNSS fix are both in latitude and longitude. A `UtmProjector` built from `map_origin_lat` and `map_origin_lon` turns both into flat metres. Lanelet2's projector already returns metres relative to the origin, so the origin is (0, 0) in `map`. [`CoordTransform`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/coord_transform.py#L24-L70) still subtracts the projected origin and an optional display offset. Both are zero today, so its conversions don't change the numbers. They are kept so a later shift between the map and the display frame needs no change in the node.

> [!IMPORTANT]
> `map_origin_lat` and `map_origin_lon` must match the origin that [[shuttle_tf_node]] uses for `map`. Otherwise the planned path and the shuttle's TF pose are offset from each other by the difference.

The frame of an incoming goal or initial pose is not checked. Both are read as `map` coordinates.

## Configuration

The parameters come from [`config/waypoint_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_waypoint/config/waypoint_params.yaml). The diagram shows the stage each group acts on.

```mermaid
flowchart LR
    load["Map load<br/>map_file<br/>map_origin_lat, map_origin_lon"] --> loc["Start tracking<br/>fix_topic, odom_topic"]
    loc --> gate["Offroad check<br/>offroad_distance_threshold_m"]
    gate -->|on the map| route["Lanelet2 route<br/>(no params)"]
    gate -->|offroad| direct["Direct curve<br/>bridge_bezier_pts"]
    route --> legs["Entry and exit curves<br/>bridge_bezier_pts"]
    legs --> thin["Thinning<br/>path_downsample_stride"]
    thin --> out["/planned_path"]
    direct --> out
    load --> viz["Map markers<br/>map_publish_period_s"]
    astar["A* search, never called<br/>planning_min_turn_radius_margin<br/>curvature_check_point_step<br/>max_candidate_routes<br/>max_search_expansions<br/>allow_lane_changes_in_search"] -.- route
    unused["read but never used<br/>relaxed_turn_radius_margin"]
    classDef dead stroke-dasharray: 5 5
    class astar,unused dead
```

The dashed boxes have no effect today. Their params are read and passed on, but nothing calls the code that uses them.

**Map and inputs**

| Parameter | Default | Meaning |
|---|---|---|
| `map_file` | `""` | Path to the Lanelet2 `.osm` map. Required. The node exits if it is empty |
| `map_origin_lat` | `42.3005` | Latitude of the `map` origin. The default is near the Mcity test track |
| `map_origin_lon` | `-83.6987` | Longitude of the `map` origin |
| `fix_topic` | `/gnss/fix` | GNSS topic for the start |
| `odom_topic` | `/ackermann_like_controller/odom` | Odometry topic for the heading |

**Offroad check**

| Parameter | Default | Meaning |
|---|---|---|
| `offroad_distance_threshold_m` | `15.0` | A goal farther than this from the nearest lanelet gets the direct curve |

**Curves and thinning**

| Parameter | Default | Meaning |
|---|---|---|
| `bridge_bezier_pts` | `8` | Steps in each Bezier curve, so a curve has this many points plus one. Clamped to at least 4 |
| `path_downsample_stride` | `5` | Keep every Nth point of the joined path, plus the last. Clamped to at least 1, where 1 keeps every point |

**Visualization**

| Parameter | Default | Meaning |
|---|---|---|
| `map_publish_period_s` | `1.0` | Period of the `/lanelet_map_markers` republish, in seconds |

**A\* search (not called)**

| Parameter | Default | Meaning |
|---|---|---|
| `planning_min_turn_radius_margin` | `1.10` | Factor on the shuttle's minimum turning radius |
| `relaxed_turn_radius_margin` | `0.85` | A looser factor. Read, but used nowhere |
| `curvature_check_point_step` | `3` | Index spacing of the three points used to estimate a radius |
| `max_candidate_routes` | `40` | Complete routes to test before giving up |
| `max_search_expansions` | `3000` | Search steps before giving up |
| `allow_lane_changes_in_search` | `false` | Whether the search may step to a side lane |

Two values come from [`shuttle_config.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/shuttle_config.py) in [[nift_bringup]], the wheelbase (2.082 m) and the maximum steering angle (0.2618 rad, about 15°). The node computes the minimum turning radius from them, $R_{min} = L / \tan\delta_{max} \approx 7.77$ m, and multiplies it by `planning_min_turn_radius_margin` to get 8.55 m. Only the A\* search uses that number. The node refuses to start if the steering angle is close to zero, since the radius would then be infinite.

## Failure modes and health

| Situation | What the node does | What you see |
|---|---|---|
| `map_file` empty | Logs an error and raises at startup | The node exits |
| Map file missing or unreadable | The Lanelet2 loader raises at startup | The node exits |
| Map loads but has no lanelets | Can't snap anything | Diagnostics `ERROR` "Lanelet2 Map is EMPTY or failed to load!" |
| No start yet | Keeps the goal and plans once a start arrives | Diagnostics `WARN` "Waiting for valid start location..." |
| GNSS fix stops | Keeps the last start. A new goal is planned from there | Nothing. The node has no staleness check |
| TF `map → base_link` missing | Ignores the lookup failure and keeps the odometry yaw | Nothing |
| Goal far off the map, or `/force_offroad` on | Publishes the direct Bezier curve | A single orange curve in RViz |
| Router finds no route | Publishes the direct Bezier curve | Same as above, with no log line |
| Goal behind the start on the same lanelet | Uses the straight segment between the two projections | Warning "Goal projects behind start on the same lanelet" |
| Goal on the start | Publishes an empty path | The controller stops |

> [!TIP]
> A path that ignores the roads usually means the offroad fallback fired. Check `Force Offroad Enabled` in the diagnostics, then check whether the goal is more than 15 m from a lane.

The diagnostics status is named `Lanelet2 Router`. Besides the level and message from the table, it reports `Map File`, `GNSS Fix Count` and `Force Offroad Enabled` ([`_diagnostics_callback`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L207-L222)). `OK` means a map is loaded and the start is on a lanelet.

### Known limitations

These come from reading the code and from runs on Lanelet2's example map. CARLA hides the first one.

> [!CAUTION]
> **The heading stays east on the real shuttle.** The heading changes only in the odometry callback, and only the CARLA bridge publishes `/ackermann_like_controller/odom`. On the shuttle the heading therefore stays 0 rad (east). The entry curve and the direct curve then leave the start pointing east, whatever way the shuttle faces. A fix is to read the heading from the TF tree on every GNSS fix.

> [!WARNING]
> **A lane change in the route makes the path turn back on itself.** Lanelet2's shortest path can step sideways into a neighbouring lane. The node joins every centerline end to start, so it jumps from the end of one lane back to the start of the lane beside it. On the example map this gave two hairpins of 166° near the start. The figure shows the effect.

<p align="center"><img src="images/lanelet2-lane-change-hairpin.svg" alt="A route with a lane change joined end to start turns back on itself twice" width="700"></p>

> [!WARNING]
> **Nothing checks the turning radius.** [`LaneletPlanner.search_alternative_feasible_path`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/lanelet_planner.py#L65-L125) is an A\* search that rejects routes tighter than the shuttle can turn, but the node never calls it. No part of the published path is checked against the 7.8 m minimum radius. The Bezier curves can be much tighter than that (see [[Bezier Path Smoothing]]).

> [!NOTE]
> **A manual start doesn't stick.** `/initialpose` sets the start, but the flag that would protect it from GNSS updates is never set. The next fix moves the start back to the GNSS position.

> [!NOTE]
> **Poses carry no orientation.** Every pose in `/planned_path` has the identity orientation. A consumer has to work out the direction of travel from consecutive points. The goal's orientation is ignored too.

## Running and testing

The node needs a map. Lanelet2's own example map (part of Karlsruhe, installed with the `lanelet2` packages) works without any shuttle data.

```bash
MAP=$(ros2 pkg prefix lanelet2_maps)/share/lanelet2_maps/res/mapping_example.osm
ros2 run nift_waypoint waypoint_node --ros-args \
  -p map_file:=$MAP -p map_origin_lat:=49.0 -p map_origin_lon:=8.4
```

In RViz, set the fixed frame to `map`, add the three marker arrays and `/planned_path`, then place a start with "2D Pose Estimate" and a goal with "2D Goal Pose". From the command line, start an echo first, then send a start and a goal.

```bash
# terminal 2
ros2 topic echo /planned_path

# terminal 3
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 1139.1, y: 535.3}}}}"
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1117.1, y: 592.4}}}"
```

On the example map this goal is about 60 m away, around a 90° bend. We got a 9-lanelet route and a 72 m path whose ends match the start and the goal. To see the fallback, send `ros2 topic pub --once /force_offroad std_msgs/msg/Bool "{data: true}"` and the same goal again. The path becomes one direct curve.

> [!TIP]
> To start from the shipped defaults, add `--params-file $(ros2 pkg prefix nift_waypoint)/share/nift_waypoint/config/waypoint_params.yaml` before the `-p` overrides. The file's `map_file` is empty, so `-p map_file:=...` is still needed.

The package tests are the standard ROS 2 linters (flake8 and pep257). There are no unit tests of the planning code yet. See [[nift_waypoint]] for how to run them.

## Background

- [[Lanelet2 Routing]] explains lanelets, the routing graph, shortest paths and the map projection.
- [[Bezier Path Smoothing]] explains cubic Bezier curves, handle length, curvature and thinning.
- [[Coordinate Frames and TF2]] explains the `map` frame and the `map → base_link` transform.
- [[GNSS RTK]] explains where the fix on `/gnss/fix` comes from.
