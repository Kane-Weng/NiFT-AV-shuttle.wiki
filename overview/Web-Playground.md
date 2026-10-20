# Web Playground

> The shuttle's real ROS 2 nodes, running in a web page on a fake ROS, with Python compiled to WebAssembly. Code: [nift_playground](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_playground)

## 1. The idea

The playground lets anyone drive the NiFT shuttle's software from a browser tab. You click a goal, press Start and watch the shuttle plan a route and follow it. You can cut its GNSS, drop an obstacle in its way or drive it by hand. Nothing is installed and nothing runs on a server.

What makes it useful is that the code in the tab is the code on the shuttle. The page doesn't run a JavaScript copy of the controller. It runs the same Python files that [[trajectory_controller]], [[waypoint_node]] and the other nodes are built from, unchanged, imported from this repo.

> [!IMPORTANT]
> **Why not a JavaScript rewrite.** Much of the shuttle's safety logic lives in the node shells, not in a library. [[trajectory_controller]] owns the GNSS, localization and obstacle watchdogs, the SAFE_STOP escalation and the speed caps. A rewrite would copy that logic once and then drift from it. With the real files, a change or a bug in a node shows up in the playground too.

Three pieces make this possible.

- **[Pyodide](https://pyodide.org)** is CPython compiled to WebAssembly. It runs ordinary Python, with numpy and pyyaml, inside a browser.
- **A fake ROS.** The nodes use a small part of ROS 2, such as parameters, topics, timers, services, TF and diagnostics. A few thousand lines of Python provide those APIs in one process, on one simulated clock.
- **Stand-ins for what a browser can't run.** Lanelet2 is C++, the GNSS client talks socket.io over the network, and the simulator runs a thread and a web server. Each one is replaced around the node, never inside it.

The playground runs the stack of the `sim_kinematic` profile of [[nift_bringup]], with the same parameter files. That is [[kinematic_sim_node]], [[beacon_node]], [[shuttle_tf_node]] or [[localization_node]], [[waypoint_node]] and [[trajectory_controller]].

## 2. Architecture

### 2.1 Page, worker and stand-ins

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/web_playground-architecture-dark.svg">
  <img alt="The page draws, a Web Worker runs Pyodide, and our unchanged nodes run on stand-ins" src="images/diagrams/web_playground-architecture-light.svg">
</picture>

1. **Page.** TypeScript, React and three.js draw the map, the path and a box with the shuttle's real size, in an RViz-like look. The map shows before any Python loads.
2. **Web Worker.** When the sim starts, a Web Worker boots Pyodide, unpacks a zip of the repo's Python files and writes the map. The worker owns the wall clock. It runs as many 50 ms ticks as the chosen speed asks for, posts the results and yields, so the page stays smooth. Page and worker talk in small JSON messages, such as `goal`, `cmd` and `state`.
3. **Stand-ins.** The next section describes them.
4. **Our nodes.** The node classes are built from the repo's files with bringup's parameters. They don't know they are in a browser.

Small playground nodes sit beside them, for the buttons, the state the page shows and optional `/obstacles`.

### 2.2 What replaces what

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/web_playground-stand-ins-dark.svg">
  <img alt="What the browser cannot run, and what takes its place around the nodes" src="images/diagrams/web_playground-stand-ins-light.svg">
</picture>

- **ROS 2 and DDS → fake ROS.** It provides `rclpy`, `tf2_ros` and `diagnostic_updater`, and 160 message types generated from the Humble `.msg` and `.srv` files. Parameters follow rcl's file precedence, timers follow rcl's catch-up rule, and messages are deep copies with typed fields, as in rclpy.
- **Lanelet2 → Lanelet2 stand-in.** [[waypoint_node]] makes about eight Lanelet2 calls. It loads the map, projects with UTM, finds the nearest lanelet, builds the routing graph and finds the shortest route. The stand-in does exactly those, in pure Python. [[Lanelet2 Routing]] explains what they mean.
- **Octane server → `BrowserOctane`.** On ROS, [[kinematic_sim_node]] runs a small socket.io server that imitates the Octane GNSS server, and [[beacon_node]] connects to it. In the browser, an in-process hub plays both ends. The payloads still come from the sim's own GNSS model.
- **Sim thread → runner.** [[kinematic_sim_node]] normally ticks in its own thread. The runner calls the same tick method once per step instead.

### 2.3 One tick

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/web_playground-tick-dark.svg">
  <img alt="One 50 ms tick in the ROS order: every due timer fires, then the messages are delivered" src="images/diagrams/web_playground-tick-light.svg">
</picture>

1. The sim clock moves forward by 50 ms.
2. [[kinematic_sim_node]] applies the last CAN command through its virtual ECU, moves the shuttle and hands GNSS payloads to `BrowserOctane`. What it sends waits in the queue.
3. Every due timer fires, in order of due time and then creation order, with nothing delivered in between. A timer faster than the tick fires once or twice per tick, as rcl does under a 20 Hz `/clock`.
4. Everything queued is delivered in order, the sim's messages first. Each callback runs to completion, and anything it publishes is delivered after it.
5. The worker sends the page a state message.

This is the order ROS gives. On ROS every node is its own process, so when `/clock` reaches a new time each timer fires on what had already arrived. The GNSS fix passes through [[beacon_node]]'s timer and then TF, so [[trajectory_controller]] acts on the fix from two ticks earlier, here as on ROS. Delivering before the timers put the shuttle 13 to 24 cm ahead of ROS.

Commands from the page are applied between ticks and logged with their tick number. So the same options and commands always give the same run, and a run can be replayed from a link.

## 3. What is faithful and what isn't

| Part | In the playground |
|---|---|
| Node code, parameters, launch set | the same files as the shuttle, unchanged |
| Planning on the map | bit-for-bit the same routes as real Lanelet2 |
| GNSS chain and watchdogs | the real chain, from the sim's GNSS model through [[beacon_node]] to the controller |
| Vehicle motion | the kinematic bicycle and shuttle plant of [[kinematic_sim_node]], not CARLA physics |
| Message timing | ROS's order within each tick, but always the same. No DDS jitter, and nothing is dropped. Repeated ROS runs spread by 1 to 6 cm, playground runs not at all |
| LiDAR | none. Obstacles come from the page, in the format `lidar_node` publishes |
| Parameters | one override. RViz map markers are published hourly instead of every second, for speed |

## 4. How it is checked

- **Reference runs.** We recorded the real stack in Docker on every test route of the map, in `direct` and `ekf` localization, plus a GNSS outage and a GNSS dead zone. The playground drives the same 16 cases. Every one has the same outcome, status sequence and planned path.

| Case | Playground against ROS |
|---|---|
| Route 02, 105 s of driving | 0.0 mm apart |
| Routes 01 to 05 and 11, both modes | shape within 5 cm and position within 10 cm, a few times the spread between repeated ROS runs |
| GNSS outage and dead zone | within 1 mm. SAFE_STOP within 2 ms |
| EKF with the realistic GNSS feed, route 04 | SAFE_STOP at 30.05 s, the same as ROS |

In the last row the feed model draws a 2 s outage, longer than the filter bridges, and both stacks stop.

- **Lanelet2, bit for bit.** The stand-in was compared with real Lanelet2 on our map and on Lanelet2's example map. Projections, centerlines, graph links, 500 nearest-lanelet queries and 750 routes all match. Where two lanelets are exactly as near, Lanelet2's answer depends on the order of C++ containers, so a clean-room module repeats that order too.
- **Messages against rclpy.** Every generated message type was checked field by field against the real rclpy classes.
- **Launch set against bringup.** Node lists and parameter sources match bringup's for ten option sets.
- **Browser against native.** The same scenarios run in native Python and in Pyodide under Node. Every message matches, with numbers equal to about 3e-9. An end-to-end test drives the page in headless Chrome to arrival, through a GNSS dropout to SAFE_STOP and back.

<details>
<summary>Where each check lives</summary>

| Check | Path in `nift_playground/` |
|---|---|
| Reference runs and their spread | `tests/reference/` |
| Playground against the reference runs | `tests/validation/` |
| EKF and realistic feed, ROS and playground | `tests/investigations/ekf_realfeed/` |
| Lanelet2 equivalence | `tests/lanelet2/` (fixtures from real Lanelet2, refreshed with `compare_real.py` in Docker) |
| Messages against rclpy | `tests/test_msgs.py` |
| fake ROS semantics | `tests/fakeros/` |
| GNSS chain | `tests/gnss/` |
| Launch set and session | `tests/test_launch_set.py`, `tests/test_session.py` |
| Bundle holds every file a run opens | `tests/test_bundle_manifest.py` |
| Native against Pyodide | `tests/pyodide/run_compare.mjs` |
| The page in a real browser | `web/scripts/e2e_pyodide.mjs` (`npm run e2e`) |

</details>

## 5. Using it

A visitor can set a goal and use Start, Stop, E-STOP and Resume as in our RViz panel, or drive by hand. Stop is a SAFE_STOP that Resume clears. E-STOP latches like on the shuttle, so only Reset recovers. The playground adds pause, step and speed, draggable obstacles, GNSS fault presets, the localization mode and feed model, and a link that replays the run exactly.

The first visit downloads about 9 MB, which the browser then caches, and the stack boots in a few seconds. A tab uses a few hundred MB of memory, most of it the fixed cost of Pyodide.

To run it locally, or to drive a route headless from the command line, follow the [playground README](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_playground/README.md).

> [!NOTE]
> The map is derived from the OpenDRIVE file of a public digital twin, [mcity/mcity-digital-twin](https://github.com/mcity/mcity-digital-twin), which is MIT licensed. Its notice ships with the map. The shuttle is drawn as a box with its real dimensions.

## 6. Background

- [[System Architecture]] shows the full stack the playground runs a part of.
- [[kinematic_sim_node]] explains the vehicle model and the virtual ECU.
- [[Lanelet2 Routing]] explains the map and the routing that the stand-in reproduces.
