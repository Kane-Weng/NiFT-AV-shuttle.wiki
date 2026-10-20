# launcher

> Picks the parts of the stack on a map, checks them and starts the system launch. This page also covers what the window drives: profiles, components, preflight checks and real versus sim. Package: [[nift_bringup]]. Code: [`launcher.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/launcher.py)

## 1. Functionality

An autonomous run is a set of cooperating processes. On the shuttle that is the CAN bridge, the GNSS reader, a pose source, the LiDAR obstacle detector, the route planner and the controller, plus tools like RViz and a bag recorder. A test day needs many different subsets. One test drives with full autonomy. Another only checks speed control. A third just records CAN traffic. Each subset has to be valid, because a controller without a path or a planner without a pose either crashes or, worse, drives on bad data.

We solve this in three layers. A **profile** names a valid subset. **Rules** reject an invalid one before anything starts. **Preflight checks** test the hardware and the network the subset needs. `system.launch.py` applies all three from the command line. The `launcher` executable puts the same logic in a window, for the person at the shuttle who wants to see the whole picture first.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/launcher-interfaces-dark.svg">
  <img alt="The launcher reads the profiles and the clicks, checks the plan and runs one ros2 launch command" src="images/diagrams/launcher-interfaces-light.svg">
</picture>

The launcher is a Qt program, not a ROS node. It publishes and subscribes to nothing. It reads the profiles, takes clicks, and when asked to check, takes one snapshot of the ROS graph to see who already publishes what. When the operator presses **Start**, it closes and replaces itself with the `ros2 launch` command in the same terminal, so the launch log and Ctrl-C work as usual.

<details>
<summary>Command-line options</summary>

| Option | Meaning |
|---|---|
| `--profile <name>` | Preset to open with. Default `none` |
| `--dry-run` | Start adds `dry_run:=true`, so the launch prints the plan and the checks and starts nothing |

</details>

## 3. Design

### 3.1 Components and profiles

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/launcher-profiles-dark.svg">
  <img alt="The twelve components in layers: each layer needs one from the layer before it" src="images/diagrams/launcher-profiles-light.svg">
</picture>

<sub>Arrows show what flows from one layer to the next. A component can run only when a component in the layer before it runs.</sub>

The stack is cut into twelve **components**. Each one is a switch that starts one node or one tool. The inputs come first: `can` is the drive-by-wire bridge, `gnss` is [[beacon_node]] and `perception` is [[lidar_node]]. The pose layer gives `map → base_link`, either from [[shuttle_tf_node]] (`localization`) or from the filter in [[localization_node]] (`filter`). The path layer is [[waypoint_node]] (`planning`), or in simulation a fixed path from a scenario file (`static_path`). Control is [[trajectory_controller]]. `longitudinal` alone gives speed control from a joystick topic, and `lateral` adds route following. `bag`, `rviz` and `web` need nothing and can run any time.

A **profile** in [`config/profiles.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/config/profiles.yaml) is a named list of components with a mode, `real` or `sim`. Any component can be switched per run, e.g. `profile:=shuttle perception:=false`.

| Profile | Mode | Runs |
|---|---|---|
| `shuttle` | real | Full autonomy, with bag and RViz |
| `shuttle_no_perception` | real | Full autonomy without `lidar_node`, so nothing stops for obstacles |
| `speed_control` | real | Speed control only, driven from `/teleop_cmd_vel` |
| `longitudinal_test` | real | CAN, GNSS and bag, so a test script can drive alone |
| `can_only` | real | Just the CAN bridge |
| `none` | real | Nothing, for switching single components on |
| `sim` | sim | Full autonomy in CARLA |
| `sim_filter_bench` | sim | Safety-filter bench with a scenario's path and obstacles |
| `sim_kinematic` | sim | Full autonomy without CARLA or a GPU |
| `sim_kinematic_path` | sim | Path following on the kinematic model, along a scenario path |

### 3.2 Rules

[`profiles.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/profiles.py) turns a profile and the per-run switches into a **plan**, and checks it. Every broken rule is reported at once.

- `localization` and `filter` need `gnss`. `planning` needs one of them.
- `longitudinal` needs `can` and `gnss`. `lateral` needs `longitudinal`, a pose and a path.
- `planning` and `static_path` both publish `/planned_path`, so only one may run. `static_path` is sim only.
- `perception` with the controller needs a pose, because the controller moves obstacles into the map frame.
- With `perception` off, the safety filter is forced to `none` and the plan prints a warning. Asking for a real filter without perception is an error, since it would see an empty road.

The two pose sources give three **localization modes**. Which components are on decides the mode, and `localization:=<mode>` sets both switches at once.

| Mode | Components | Who publishes `map → base_link` |
|---|---|---|
| `direct` | `localization` | `shuttle_tf_node`, from the latest GNSS pair. Every shipped profile |
| `ekf` | `filter` | The filter, predicted to now. The controller follows the filter's status |
| `shadow` | both | `shuttle_tf_node`. The filter runs beside it for recording only |

### 3.3 Preflight checks

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/launcher-preflight-dark.svg">
  <img alt="Every enabled component is checked in parallel, and any FAIL stops the launch" src="images/diagrams/launcher-preflight-light.svg">
</picture>

[`preflight.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/preflight.py) runs the `check()` of every enabled component in a thread pool, so the whole preflight takes as long as the slowest check, a few seconds. Each check returns lines with a level. OK and WARN let the launch go on. FAIL stops it with what to do, e.g. the `ip link` command that brings the CAN interface up. SKIP marks what can't be checked before launch, like the simulator's GNSS server, which only exists once the simulator runs.

On top of the component checks there is one generic check. Each component lists the topics only it may publish, and the preflight fails if something already publishes one. This catches a second launch or a forgotten test script that would fight the controller on `/to_can_bus`.

<details>
<summary>What each component checks</summary>

| Component | Checks |
|---|---|
| `can` (real) | The interface exists, is CAN, is UP at 500 kbit/s and not BUS-OFF; then 1 s of listening (no frames is a WARN) |
| `can` (sim) | The CARLA server answers and its version matches the client; the GNSS emulator's port is free. Kinematic: only the port, and a WARN for scenario obstacles it can't simulate |
| `gnss` (real) | The `.env` settings exist; the GNSS server is reachable, accepts the key, and both antennas send a new position within 5 s |
| `perception` | The parameter file exists; on the shuttle, something already publishes `/scan` |
| `planning` | The Lanelet2 map exists and loads with lanelets; load warnings are a WARN |
| `static_path` | The scenario file has at least two waypoints |
| `bag` | Free disk where the bags go: FAIL under 1 GB, WARN under 5 GB |
| `rviz` | A display exists |
| `web` | `rosbridge_server` is installed and port 9090 is free |
| all | Nothing else already publishes the component's outputs, e.g. `/to_can_bus`, `/gnss/fix`, `/obstacles`, `/planned_path` |

</details>

### 3.4 Real or sim

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/launcher-real-sim-dark.svg">
  <img alt="The mode only swaps the vehicle side; the nodes after it are the same" src="images/diagrams/launcher-real-sim-light.svg">
</picture>

The mode only swaps the vehicle side. On the shuttle, `can` starts the `ros2_socketcan` bridge on `can0`, and `beacon_node` reads the real GNSS server with the credentials from its `.env` file. In sim, `can` can't be switched off, because the simulator is the vehicle. It is [[carla_bridge_node]] by default or [[kinematic_sim_node]] with `sim_backend:=kinematic`. The simulator decodes our CAN frames in a virtual ECU and serves GNSS over the same socket.io protocol. The launch points `beacon_node` at that emulator through its environment and starts it only once the emulator logs that it listens. Everything after the vehicle side runs unchanged, with `use_sim_time` set.

### 3.5 Start-up

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/launcher-startup-dark.svg">
  <img alt="Start-up: plan, checks, inputs, then planning and control after auth_ok" src="images/diagrams/launcher-startup-light.svg">
</picture>

The launch holds planning and control back until `beacon_node` prints `auth_ok`. An event handler watches the beacon's output and starts them the first time the marker appears. The launch registers its event handlers before any process starts, so the marker can't be missed.

### 3.6 The map window

The window draws the components as stations on a transit-style map, inputs at the bottom and each row needing the one below it. All the logic sits in [`launcher_model.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/launcher_model.py), which has no Qt and asks `profiles.py` whether each change is allowed. So the window can't offer a combination the launch would reject.

| State | Looks | A click |
|---|---|---|
| On | Solid | Switches it off, with everything that needed it |
| Available | Pulsing | Switches it on |
| Blocked | Gray | Says what it needs and points at it. A double-click switches it on with all it needs |
| Locked | Lock | `can` in sim. Always on |

The side panel shows the preset, the mode, the launch arguments, warnings and the exact command. **Check** runs the preflight in the background and marks each station. **Start** asks first when the selection is unchecked or a check failed, and then adds `checks:=false`.

## 4. Configuration

The profiles live in `config/profiles.yaml`. A profile may also set defaults for launch arguments under `args:`, and the command line still wins.

<details>
<summary>All launch arguments of system.launch.py</summary>

| Group | Arguments |
|---|---|
| Run | `profile`, `mode` (real, sim), `dry_run`, `checks` |
| Components | `can`, `gnss`, `localization` (also a mode name), `filter`, `perception`, `planning`, `static_path`, `longitudinal`, `lateral`, `bag`, `rviz`, `web` |
| Shuttle | `can_interface` (default `can0`) |
| Safety | `filter_type` (distance_stop, cbf, potential_field, none), `perception_yaml`, `gnss_checks` |
| Map | `map_file` (default `lanelet2_odr2024.osm`), `map_origin_lat`, `map_origin_lon` (defaults from [[nift_common]]) |
| Sim | `sim_backend` (carla, kinematic), `carla_host`, `carla_port`, `ego_blueprint`, `scenario_file`, `spawn_x`, `spawn_y`, `spawn_yaw`, `time_factor`, `lockstep` |
| Sim GNSS | `gnss_feed` (real, ideal), `gnss_dead_zones`, `gnss_seed`, `gnss_faults` |
| Tools | `rviz_layout` (single, split) |

</details>

## 5. Failure modes and health

The preflight catches what is wrong before the start. A few failures can only happen later, and the stack handles them in the nodes.

<details>
<summary>Failures after the start</summary>

| Failure | What happens |
|---|---|
| CAN interface can't be opened | The launch watches for the bridge's error and shuts the whole launch down |
| CAN bus goes quiet later | Nothing detects it yet |
| GNSS antenna silent for 0.5 s | `beacon_node` stops publishing, and the controller stops the shuttle |
| No obstacles for 0.5 s with a safety filter | The controller stops the shuttle and refuses to start navigation until they return |
| A check itself crashes | Reported as a FAIL with the exception, never as a pass |

</details>

## 6. Running and testing

```bash
ros2 run nift_bringup launcher                        # open with no components
ros2 run nift_bringup launcher --profile sim_kinematic
ros2 run nift_bringup launcher --dry-run              # Start only prints the plan and checks
```

`test_launcher_model.py` covers the window's logic without a display. `test_profiles.py` and `test_preflight.py` cover the rules and the checks. See [[nift_bringup]] for how to run them.

## 7. Background

- ROS 2 launch: [launch tutorials](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html), [substitutions](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-Substitutions.html), [event handlers](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-Event-Handlers.html), [launch for large projects](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-ROS2-Launch-For-Large-Projects.html) and the [launch design article](https://design.ros2.org/articles/roslaunch.html).
- ROS 2 [parameters](https://docs.ros.org/en/humble/Concepts/Basic/About-Parameters.html), for how parameter files and overrides combine.
- [[SocketCAN]] for the CAN interface checks, [[GNSS-RTK]] for the GNSS server, [[Coordinate-Frames-and-TF2]] for `map → base_link`, [[Lanelet2-Routing]] for the map check, [[Localization-Filter]] for the `ekf` and `shadow` modes, [[CARLA]] for the simulator and [[rosbridge]] for the `web` component.
