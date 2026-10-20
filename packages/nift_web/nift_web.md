# nift_web

> A browser dashboard for the shuttle. It shows the shuttle on a map with its route, obstacles, telemetry and node health, and it sends goals, mode changes and stop commands. Code: [nift_web](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_web) (the bridge) and [nift_web_frontend](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_web_frontend) (the app)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_web-role-dark.svg">
  <img alt="rosbridge connects the ROS 2 nodes to the dashboard in a browser" src="images/diagrams/nift_web-role-light.svg">
</picture>

The dashboard has two halves. `nift_web` is a small ROS 2 package with one launch file. It starts `rosbridge_websocket`, a standard server from rosbridge_suite. The server joins the ROS 2 graph like any node, and it also opens a WebSocket on port 9090. `nift_web_frontend` is a React app that runs in a web browser. It opens that WebSocket and talks to the stack in JSON. [[rosbridge]] explains the protocol and the library the app uses, roslibjs.

The browser needs no ROS install. A laptop on the same network as the shuttle's computer can open the dashboard, which is handy during a test drive. The dashboard is optional. The stack runs the same without it, and RViz shows the same data on the computer itself.

We built it for two reasons. An operator next to the shuttle wants a simple screen with a map and a big stop button, not RViz. And a web page is the easiest way to show the stack to people who don't use ROS.

## 2. Nodes

`nift_web` has no node of its own. Its launch file starts `rosbridge_websocket` from the apt package `ros-humble-rosbridge-server`. The frontend isn't a ROS node either. Through rosbridge it reads and writes topics like one, so this page treats the two halves together.

## 3. The dashboard

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_web-panels-dark.svg">
  <img alt="What each dashboard panel reads and what it sends back" src="images/diagrams/nift_web-panels-light.svg">
</picture>

The page is a full-screen map with a sidebar. The header shows the connection to rosbridge: yellow while connecting, green when connected, red when it drops. The app retries every 3 seconds, so restarting the stack doesn't need a page reload.

| Panel | Shows | Sends |
|---|---|---|
| `MapView` | OpenStreetMap tiles with the Lanelet2 road network, the planned path, the obstacles, the goal and the shuttle as an arrow turned to its heading | `/goal_pose` when the operator clicks the map in goal mode |
| `ControlPanel` | AUTO, MANUAL, SAFE STOP or E-STOP, and the controller's reply to each button | Start Navigation, Stop, E-STOP, Resume, the mode toggle, and manual driving |
| `TelemetryPanel` | the controller's `/nav_telemetry` text as a table, and a speed history chart | |
| `ObstacleRadar` | the obstacles around the shuttle, with distance rings | |
| `NodeHealthChecker` | every status on `/diagnostics`, with the worst level as a summary bar | |

### 3.1 Topics and services

The topic table shows what one message looks like. The examples tell one small story: the shuttle drives a route at 1.8 m/s with an obstacle 6 m ahead.

<details>
<summary>All 9 topics the dashboard reads</summary>

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/gnss/fix` | `lat 42.30051, lon −83.69872` | the shuttle's position, for the arrow on the map | `sensor_msgs/NavSatFix` |
| `/gnss/heading_deg` | `90.0` | facing east, the arrow's rotation | `std_msgs/Float64` |
| `/gnss/vel` | `twist.linear.x 1.8` | 1.8 m/s, for the speed chart | `geometry_msgs/TwistStamped` |
| `/planned_path` | 240 poses in `map` | the cyan route line | `nav_msgs/Path` |
| `/lanelet_map_markers` | a few hundred line strips | the blue road network | `visualization_msgs/MarkerArray` |
| `/obstacles` | one polygon, 4 corners, 6.2 m ahead in `base_link` | one obstacle, a red shape on the radar and the map | `geometry_msgs/PolygonStamped` |
| `/tf` | `map → base_link`, `x 40.0, y −18.0`, yaw 0° | the shuttle facing east, to put the obstacles on the map | `tf2_msgs/TFMessage` |
| `/nav_telemetry` | `STATUS:    NAVIGATING` then `Curr V: 1.80 m/s`, `Obs Dist: 4.48 m`, … | one row per line in the table | `std_msgs/String` |
| `/diagnostics` | `beacon_node: OK`, `lidar_node: OK` | one row per status | `diagnostic_msgs/DiagnosticArray` |

</details>

<details>
<summary>All 7 topics and services the dashboard sends</summary>

| Name | Kind | Example | Reads as |
|---|---|---|---|
| `/goal_pose` | topic, `geometry_msgs/PoseStamped` | `x 52.4, y −18.0` in `map` | plan a route to this point ([[waypoint_node]]) |
| `/teleop_cmd_vel` | topic, `geometry_msgs/Twist` at 10 Hz while a key is held | `linear.x 1.0, angular.z 0.17` | 1 m/s with 10° of steering, in manual mode |
| `/start_navigation` | service, `std_srvs/Trigger` | `{}` | follow the planned path |
| `/toggle_manual_mode` | service, `std_srvs/Trigger` | `{}` | switch between AUTO and MANUAL |
| `/safe_stop` | service, `std_srvs/Trigger` | `{}` | pause now. A driving shuttle brakes into SAFE_STOP, which `/resume` leaves |
| `/trigger_estop` | service, `std_srvs/Trigger` | `{}` | latch ESTOP, with the E-stop frame and full brake, until a controller restart and a shuttle power cycle |
| `/resume` | service, `std_srvs/Trigger` | `{}` | leave SAFE_STOP for IDLE |

</details>

The five services and `/teleop_cmd_vel` belong to [[trajectory_controller]]. Note that `angular.z` on `/teleop_cmd_vel` carries a steering angle in radians, not a turn rate. That is how the controller reads it.

### 3.2 Setting a goal and starting a run

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_web-goal-dark.svg">
  <img alt="Setting a goal and starting navigation from the dashboard" src="images/diagrams/nift_web-goal-light.svg">
</picture>

The operator presses Set Goal and clicks the map. The app converts the click from latitude and longitude into `map` metres and publishes `/goal_pose`. [[waypoint_node]] plans a route and publishes `/planned_path`, which rosbridge forwards to the browser as JSON, and the route appears on the map. Start Navigation calls the Trigger service. The controller starts to follow the path, and the next `/nav_telemetry` message switches the status to NAVIGATING. The button shows the controller's reply. If the controller refuses, for example without a path or in SAFE_STOP, the button reads "Not Started" and the reason appears under it.

### 3.3 The control panel

The panel reads the `STATUS` line of `/nav_telemetry` to decide which view to show. Every button shows what the controller answered, so a refusal or a failed call is never shown as a success.

- **AUTO** (any other status): Set Goal, Start Navigation, Stop and E-STOP. Stop is enabled only while NAVIGATING.
- **MANUAL**: two sliders for speed (0 to 3 m/s) and steering (0 to 15°), and the keys W, A, S and D or the arrow keys. While a key is held the panel publishes a `Twist` every 100 ms. When the last key is released it sends one zero `Twist` and then nothing. The controller keeps the last command, so that zero is the stop. A page that loses focus sees no key releases, so it releases every key. Space always sends a zero. When reversing, the steering sign flips, so the left key always turns left. Stop and E-STOP sit below.
- **SAFE STOP**: a warning, Resume and E-STOP. The mode toggle is disabled until the operator resumes.
- **E-STOP**: the controller's latched `ESTOP`. It refuses to start, resume or switch mode until it restarts, and the shuttle's own latch needs a power cycle. The view shows a notice and E-STOP.

The two stop buttons do different jobs. **Stop** is the pause. It calls `/safe_stop`, the controller brakes into SAFE_STOP, and Resume continues. **E-STOP** latches, and its button says so. It is for emergencies, not for a pause.

> [!CAUTION]
> The browser E-STOP travels through software. It asks the controller to latch its ESTOP over the network, so it depends on Wi-Fi, rosbridge and the controller all working. It never replaces the shuttle's physical emergency stop.

### 3.4 Map coordinates

The stack works in a flat `map` frame, in metres east and north of a fixed origin. Leaflet, the map library, works in latitude and longitude. `coordinates.ts` converts between them with `proj4` and UTM zone 17N, the projection Lanelet2's `UtmProjector` uses for our origin. [[Coordinate Frames and TF2]] explains the frames.

Obstacles arrive in `base_link`, relative to the shuttle. [[lidar_node]] sends one polygon per obstacle, all with the stamp of their LiDAR frame, and an empty polygon when it sees nothing. The app collects the polygons of the latest frame the same way [[trajectory_controller]] does. For the map it moves each polygon into `map` with the latest `map → base_link` transform from `/tf`. The radar draws the `base_link` points as they are.

## 4. Launch files

`web.launch.py` starts `rosbridge_websocket` with two arguments, `port` and `address`. The system launch in [[nift_bringup]] includes it when `web:=true`, and its preflight check makes sure port 9090 is free first.

```bash
ros2 launch nift_web web.launch.py                      # all interfaces, port 9090
ros2 launch nift_web web.launch.py address:=127.0.0.1   # this machine only

cd nift_web_frontend && npm ci && npm run dev           # then open http://localhost:5173
```

## 5. Configuration

| Setting | Where | Default | Effect |
|---|---|---|---|
| `port` | launch argument | `9090` | the WebSocket port |
| `address` | launch argument | `0.0.0.0` | which network interfaces rosbridge listens on |
| `max_message_size` | `web.launch.py` | 10 MB | big enough for the map's `MarkerArray` in one message |
| `VITE_ROS_URL` | environment or `.env.local` | `ws://localhost:9090` | where the app looks for rosbridge |

The browser runs on the operator's machine, so `localhost` in `VITE_ROS_URL` means that machine. To open the dashboard from a laptop, set `VITE_ROS_URL=ws://<host>:9090` before `npm run dev`. The Vite dev server already listens on all interfaces.

A few values in the app are copies of [[nift_common]]: the map origin, the UTM zone, the shuttle's length and width (for the radar) and the 15° steering limit (for the slider). TypeScript can't import Python, so each copy carries an `owner: nift_common/...` comment, and `test_consistency.py` in `nift_common` fails when a copy drifts.

> [!WARNING]
> rosbridge has no login. Anyone who can reach port 9090 can publish `/teleop_cmd_vel` or call `/start_navigation`. Keep the shuttle on a private network, or bind to `127.0.0.1` and use an SSH tunnel. [[rosbridge]] lists more ways to lock it down.

## 6. Known limitations

- The controller has no timeout on `/teleop_cmd_vel`. If the connection drops while a key is held, the final zero never arrives and the shuttle keeps the last command until another stop.
- The controller publishes no status in IDLE until something changes. After a controller restart the panel keeps the last status it saw, for example E-STOP, until a new one arrives or the page reloads.
- The map shows obstacles only after a `map → base_link` transform has arrived. The radar doesn't need one.
- The radar rings (0.8 m, 2 m and 10 m) are fixed in the code. They mirror the settings of the [[Safety Filters]] but aren't checked against them.

## 7. Tests

`nift_web` has no unit tests. The app has a few, for the obstacle frames and the control panel's logic. Four checks cover both.

```bash
colcon build --packages-select nift_web          # installs the launch file
cd nift_web_frontend && npm ci && npm run build  # type-checks with tsc, then bundles
npm test                                         # unit tests, Node's own test runner (Node 22.6 or newer)
colcon test --packages-select nift_common        # test_consistency checks the copied values
```

`nift_web_frontend` holds a `COLCON_IGNORE` file, so colcon never looks inside it or its `node_modules`.
