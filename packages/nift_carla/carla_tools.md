# carla_tools

> The command line tools of `nift_carla`: check a CARLA server, pick spawn points, check that the map lines up, watch and probe the simulated shuttle, and run and score test routes on either backend. Package: [[nift_carla]]. Code: [`nift_carla/tools/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_simulation/nift_carla/nift_carla/tools)

## 1. Overview

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_tools-groups-dark.svg">
  <img alt="The command line tools, grouped by the job they do" src="images/diagrams/carla_tools-groups-light.svg">
</picture>

Each tool is a `ros2 run nift_carla <tool>` entry point. The names tell you what they need. A `carla_*` tool talks to a CARLA server (`--host`, default `localhost`) or works for the CARLA backend only. A `sim_*` tool works with either backend, CARLA or [[kinematic_sim_node]]. `static_waypoint_publisher` is a small ROS node that the bench launch files start for you.

> [!IMPORTANT]
> No tool calls `world.tick()`. Only [[carla_bridge_node]] ticks the world, so every tool can run next to a live simulation. [[CARLA]] explains why.

## 2. Server and spawn

**`carla_smoke_test`** is the first thing to run on a new server. It needs no ROS stack. It checks, in order, that the server answers and lists the twin's map, that the map loads and its OpenDRIVE georeference matches what we expect, how far CARLA's own GNSS sensor is from our projection, the wheelbase and size of candidate ego vehicles, and finally a synchronous tick benchmark with a LiDAR attached. The tick must stay well under 50 ms for real time.

**`carla_pick_spawn`** helps choose where the shuttle starts. Without `--host` it scans the Lanelet2 map for straight chains of lanelets and prints a start pose and evenly spaced waypoints, ready to paste into a scenario file. With `--host` it lists CARLA's spawn points in our `map` frame with the nearest lanelet, so a spawn is both on a CARLA road and on the routing graph.

## 3. Map alignment

The stack plans on a Lanelet2 map, and the vehicle drives on CARLA's OpenDRIVE roads. If the two maps disagree, a perfect controller still drives off the CARLA road. These two tools check the agreement.

**`carla_draw_lanelets`** draws the Lanelet2 map into the running world as debug lines, centrelines in green and lane bounds in blue. Look at it with `carla_camera_view` or the spectator.

**`carla_check_alignment`** measures it. It samples every lanelet centreline, finds the nearest CARLA lane at the road's height, and reports the lateral offsets. It accepts a map when the 95th percentile is under 0.5 m and the mean bias under 0.3 m. The shape of the error also points at the cause.

- A constant offset means the georeference or the map origin is wrong.
- A rotation or scale in the fitted transform means a sign or projection bug in the coordinate chain.
- A large error with an identity fit means the two maps simply disagree, and no transform will fix it.

Our map, `lanelet2_odr2024.osm`, is generated from the twin's own 2024 OpenDRIVE. Against the world a stock CARLA server loads, 506 of its 507 lanelets sit within 1 m of CARLA's lanes.

## 4. Drive and watch

**`carla_camera_view`** shows the world. The server renders off-screen, so the tool attaches an RGB camera, behind and above the ego when the bridge has spawned one, and shows the frames in a window. With `--ros` it also publishes them on `/carla/camera/image_raw`. `--snapshot` saves one frame and exits. Ask for a frame rate that divides the 20 Hz tick (20, 10, 5), or the frame spacing gets uneven. A window tops out near 10 Hz, so use `--no-window` with `--ros` for more.

**`carla_step_response`** measures how the simulated shuttle answers pedal and brake steps. It sends real `0x101` frames on `/to_can_bus`, like the controller, teleports to the same spot before each step, and reads the ground-truth speed. Run it against the bridge alone, with nothing else driving. With the default shuttle plant it shows the plant's response. With `dbw.plant: carla` it is how we shaped CARLA's powertrain. The default start lane runs slightly downhill, which adds about 0.24 m/s² to the measured accelerations.

**`static_waypoint_publisher`** publishes a scenario's `waypoints:` as a `nav_msgs/Path` on `/planned_path`, in place of [[waypoint_node]]. It uses transient local QoS and republishes every 5 s, so a controller that starts later still gets the path. The filter bench profiles start it as the `static_path` component.

## 5. Route tests

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_tools-route-run-dark.svg">
  <img alt="What sim_route_run does for one route, from launch to metrics" src="images/diagrams/carla_tools-route-run-light.svg">
</picture>

The route tools turn "does the controller still drive well" into numbers we can compare between versions. Test routes live in [`config/test_routes.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/test_routes.yaml). Each has a spawn, a goal and a timeout, from long straights to turns and loops. Routes 01 to 12 run on the shipped map. Routes 13 and 14 use the north-east roundabout, which only the twin's 2025 world has, so they don't run on it.

**`sim_route_run`** runs one route end to end, headless. It launches the stack with the route's spawn (the kinematic backend by default, `--backend carla` for CARLA), waits until navigation can start and GNSS flows, and records a bag. It sends the goal, starts navigation, and waits in sim time until the shuttle arrives, stops for safety, stalls or times out. Then it closes the bag cleanly, shuts the launch down and checks nothing is left running. It refuses to start when another sim already runs, unless `--attach` asks it to use that one. The exit code is 0 for a completed route and 1 for a failed one.

**`sim_route_metrics`** scores a bag. Cross-track error and heading error come from the ground-truth odometry against the planned path, leaving out the first and last metres. It also reports steering rate and chatter from the CAN frames, cruise speed, arrival speed, where the shuttle came to rest against the path end, and the same numbers inside each turn. Durations come from message stamps, so runs faster than real time are measured correctly.

**`sim_route_plot`** draws one PNG per run: the route on the map, zoom panels on the turns and the path end, and the goal approach with speed and pedal and brake counts. Several bags of one route overlay, to compare variants.

**`sim_gnss_bench`** is the GNSS fault-injection bench. For each scenario in [`config/gnss_faults.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/gnss_faults.yaml) (a dropout, a jump, a frozen antenna and so on, placed on a straight or a turn), it runs the route with that fault and scores the result. It compares the pose the stack believed, from `/tf`, against ground truth, and checks whether the shuttle stopped when it should. One row per scenario goes into a scorecard. The pass thresholds in the file are proposals, not settled targets.

**`carla_eval_route`** is the older evaluation of a hand-recorded CARLA bag. It reports cross-track error, the GNSS pose error after moving the antenna fix to `base_link`, heading error and speed.

## 6. Reference

<details>
<summary>All 12 tools, with their main options</summary>

| Command | Needs | Main options |
|---|---|---|
| `carla_smoke_test` | CARLA server | `--host`, `--port`, `--map`, `--skip-load`, `--ticks` |
| `carla_pick_spawn` | Lanelet2 map, optional server | `--straight-min` (70 m), `--max-spread` (3°), `--step` (10 m), `--top`, `--host` |
| `carla_draw_lanelets` | CARLA server | `--host`, `--map`, `--life` (0 = forever), `--z`, `--no-bounds` |
| `carla_check_alignment` | CARLA server | `--host`, `--map`, `--step` (5 m), `--worst` |
| `carla_camera_view` | CARLA server | `--host`, `--width`, `--height`, `--fps` (10), `--fov`, `--pose X Y YAW`, `--chase BACK UP PITCH`, `--ros`, `--topic`, `--no-window`, `--snapshot` |
| `carla_step_response` | the bridge, nothing else driving | `--pedal`, `--brake` (counts), `--step-s`, `--v-cap`, `--brake-from`, `--reset-pose`, `--no-reset`, `--csv` |
| `static_waypoint_publisher` | a scenario file | parameter `scenario_file` |
| `sim_route_run` | a built workspace | `route`, `--list`, `--backend` (kinematic or carla), `--time-factor`, `--attach`, `--rviz`, `--map-file`, `--extra`, `--out`, `--timeout`, `--stall-s`, `--plot` |
| `sim_route_metrics` | a bag or run dir | `bags...`, `--json` |
| `sim_route_plot` | a bag or run dir | `bags...`, `-o`, `--map-file`, `--labels`, `--max-turns` |
| `sim_gnss_bench` | a built workspace | `scenarios...`, `--list`, `--backend`, `--time-factor`, `--extra`, `--out`, `--resume`, `--score-only DIR` |
| `carla_eval_route` | a CARLA bag | `bag`, `--lever-arm`, `--odom` |

</details>

<details>
<summary>Typical commands</summary>

```bash
ros2 run nift_carla carla_smoke_test                         # new server: map, georeference, tick benchmark
ros2 run nift_carla carla_pick_spawn --straight-min 70       # straight lanes for a bench scenario
ros2 run nift_carla carla_check_alignment --step 2           # does the Lanelet2 map sit on CARLA's lanes?
ros2 run nift_carla carla_camera_view --ros --no-window      # chase camera into RViz
ros2 run nift_carla sim_route_run --list                     # the test routes
ros2 run nift_carla sim_route_run 04 --time-factor 5 --plot  # right turn, kinematic backend
ros2 run nift_carla sim_route_metrics runA runB              # one table row per run
ros2 run nift_carla sim_gnss_bench --out ~/bench/base        # every GNSS fault scenario
```

</details>

## 7. Tests

`test_route_metrics.py` covers the geometry, time mapping and steering functions of `sim_route_metrics`, and `test_gnss_bench.py` the bench's scoring. The CARLA tools need a live server and have no unit tests.
