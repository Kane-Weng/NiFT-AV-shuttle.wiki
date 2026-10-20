# nift_carla

> The simulator of the NiFT shuttle. It plays the drive-by-wire ECU, the GNSS beacons and the LiDAR, so the rest of the stack runs its real-vehicle code in a simulated world. Code: [`nift_simulation/nift_carla/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_simulation/nift_carla)

## 1. What the simulator is

A simulator for an autonomous vehicle has one job: let the software drive something that answers like the real vehicle, without the risk and the setup time. Many projects give the simulator its own interface, for example a velocity topic that a sim-only branch of the controller publishes. Then the code that drives the real vehicle is never tested.

We take the other route. The simulator replaces the hardware, not the software. On the shuttle the stack talks to three pieces of hardware:

- the **drive-by-wire ECU**, over CAN ([[Drive by Wire]]),
- the **Octane server**, which relays the two RTK GNSS beacons over socket.io ([[GNSS RTK]]),
- the **LiDAR**, as a point cloud on `/scan`.

`nift_carla` plays all three. [[trajectory_controller]] sends the same CAN frames, [[beacon_node]] connects to an emulated Octane server with the same handshake, and [[lidar_node]] reads the same point cloud. No node in the stack has a simulation branch. Only launch settings differ, such as the Octane URL and `use_sim_time`.

The package has two backends with one contract:

- **CARLA bridge** ([[carla_bridge_node]]). It connects to a [[CARLA]] 0.9.15 server that runs the public [Mcity Digital Twin](https://github.com/mcity/mcity-digital-twin), a 3D model of the test track where the shuttle drives. CARLA adds terrain, props, other actors and a LiDAR. It needs an NVIDIA GPU with at least 6 GB.
- **Kinematic backend** ([[kinematic_sim_node]]). A kinematic bicycle model on a flat, empty world. No CARLA, no GPU, no LiDAR. It starts in seconds and can run faster than real time.

## 2. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_carla-role-dark.svg">
  <img alt="nift_carla takes the stack CAN frames and serves the GNSS, LiDAR and clock" src="images/diagrams/nift_carla-role-light.svg">
</picture>

The controller's CAN frames go in on `/to_can_bus`. Either backend turns them into motion and serves the sensors back: GNSS as socket.io events from the Octane emulator, the LiDAR on `/scan` (CARLA only), and the clock on `/clock`. The loop then closes through the stack as on the shuttle. [[beacon_node]] feeds [[shuttle_tf_node]], [[waypoint_node]] plans and [[trajectory_controller]] follows.

The backend also publishes the ground truth pose on `/ackermann_like_controller/odom`. Nothing in the stack reads it. It is there for the evaluation tools, which compare what the stack believed with where the vehicle really was. The simulator publishes no TF. `robot_state_publisher` and [[shuttle_tf_node]] build the tree from the URDF and from GNSS, exactly as on the shuttle.

### 2.1 How the parts fit

Both backends run the same four steps every tick (20 Hz of sim time). Three of them are shared code:

| Step | Module | What it does | Shared |
|---|---|---|---|
| 1. Virtual ECU | `carla_dbw.py` | decodes the `0x101` command and `0x100` E-stop frames with the protocol code of [[nift_common]]. It holds the brake when commands stop and latches the E-stop, like the real ECU | yes |
| 2. Shuttle plant | `shuttle_plant.py` | turns pedal and brake counts into the speed the real shuttle would reach. It was fitted to a longitudinal test on the shuttle: dead time, engagement delay, rate limit and the measured braking | yes |
| 3. Motion | CARLA physics, or `kinematic_model.py` | moves the vehicle at that speed and steering angle | no |
| 4. GNSS | `sim_gnss.py`, `octane_emulator.py` | computes both antenna fixes from the pose, adds noise, dropouts, dead zones or scheduled faults if asked, and serves them as Octane `beacon_update` events | yes |

So a change to the CAN protocol, the plant or the GNSS model reaches both backends at once. This is also why Gazebo was dropped. It could not run the CAN path, and two simulators with different interfaces doubled every interface change.

[[carla_scenario_node]] is the third node. It reads a scenario file and spawns its obstacles in CARLA (pedestrians, cones, parked cars), so the safety filter has something to react to. It never steps the world. Only the bridge does that, as [[CARLA]] explains.

### 2.2 Which backend for what

| | CARLA bridge | Kinematic backend |
|---|---|---|
| Lateral motion | CARLA's tyre physics on the vehicle body | bicycle model on the shuttle's geometry, no tyre slip |
| World | the twin: terrain, props, scenario obstacles | flat and empty |
| LiDAR, perception, safety filter | yes | no |
| Needs | a CARLA server, an NVIDIA GPU with at least 6 GB, the `carla` client | nothing beyond the build |

On five test routes both backends tracked the path to within a few centimetres of each other, and the speed tests matched within 0.05 m/s. So the kinematic backend is good for control tuning. Aggressive turns and anything that needs perception are confirmed in CARLA or on the shuttle.

> [!NOTE]
> The default CARLA vehicle, `vehicle.nift.shuttle`, only exists in a server built from source with the shuttle's body. That body comes from the shuttle's CAD model, which is not public. A stock CARLA server works with `ego_blueprint:=vehicle.nissan.micra`. The virtual ECU then maps each steering command onto the shuttle's turning circle, so the Micra turns like the shuttle.

## 3. Nodes

| Node | What it does |
|---|---|
| [[carla_bridge_node]] | owns the CARLA world and its clock, drives the ego vehicle from the stack's CAN frames, and serves GNSS, LiDAR and ground truth |
| [[kinematic_sim_node]] | the same contract without CARLA: virtual ECU, shuttle plant, bicycle model and GNSS on a flat world |
| [[carla_scenario_node]] | spawns the obstacles of a scenario file as CARLA actors |

The package also has command line tools: a server check, spawn and map-alignment helpers, a camera view, step responses, and a runner that drives test routes and scores them. [[carla_tools]] describes them.

## 4. Launch files

The bringup launcher starts the simulator through a profile, together with the stack. See [[nift_bringup]].

| Profile | Launch file it includes | Nodes |
|---|---|---|
| `sim` | `carla_bridge.launch.py` | `carla_bridge_node` |
| `sim_filter_bench` | `carla_bridge.launch.py` with a scenario file | `carla_bridge_node`, `carla_scenario_node`, plus `static_waypoint_publisher` for the path |
| `sim_kinematic` | `kinematic_sim.launch.py` | `kinematic_sim_node` |
| `sim_kinematic_path` | `kinematic_sim.launch.py` with a scenario file | `kinematic_sim_node`, plus `static_waypoint_publisher` |

Any shuttle profile also runs in simulation with `mode:=sim`, and `sim_backend:=kinematic` picks the kinematic backend. Each launch file also works alone, without the stack:

```bash
ros2 launch nift_carla kinematic_sim.launch.py      # no CARLA needed
ros2 launch nift_carla carla_bridge.launch.py       # a CARLA server must be running
```

The CARLA server runs in Docker. `docker/build.sh` builds an image from the official CARLA image and the twin's packaged content, and `docker/run_carla.sh` starts it headless. Its settings are environment variables (`CARLA_IMAGE`, `CARLA_GPUS`, `CARLA_QUALITY` and others). The twin stays in its own repository and is never copied into ours. The [package README](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/README.md) has the steps, and [[Docker and GPU]] explains the GPU setup.

## 5. Configuration

| File | Feeds | Holds |
|---|---|---|
| [`config/carla_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/carla_params.yaml) | both backends | connection, time, spawn, ECU, plant, sensors, GNSS and Octane settings. The kinematic backend reads the same section and ignores the CARLA-only keys |
| [`config/perception_carla.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/perception_carla.yaml) | [[lidar_node]] in simulation | stricter clustering for the twin's crowned road and curbs |
| [`config/scenarios/filter_bench.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/scenarios/filter_bench.yaml) | [[carla_scenario_node]], `static_waypoint_publisher` | spawn pose, waypoints and obstacles of the safety-filter bench |
| [`config/gnss_dead_zones.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/gnss_dead_zones.yaml), [`config/gnss_faults.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/gnss_faults.yaml) | the GNSS model | named areas without GNSS, and fault scenarios for the GNSS bench |
| [`config/test_routes.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/test_routes.yaml) | `sim_route_run` | the test routes, each a spawn pose and a goal |

The shuttle's own facts are not repeated here. Mass, steering limit, governor and the sensor mounts come from `vehicle.yaml` in [[nift_common]], which the URDF also loads. So the simulator samples its sensors where the TF tree says they are. The map origin comes from `site.py` in the same package.

## 6. Tests

The tests cover the shared cores and the kinematic backend. None of them needs a CARLA server or the `carla` Python package, so they run in CI.

<details>
<summary>All 15 test files</summary>

| Test | Checks |
|---|---|
| `test_carla_dbw.py` | the virtual ECU: frame decoding, watchdog, E-stop latch, power cycle, the steering map |
| `test_shuttle_plant.py` | the plant reproduces the fitted shuttle behaviour: steady speeds, rise, dead time, braking |
| `test_kinematic_model.py` | the bicycle model: turning circle, exact arcs at any tick length, reverse, steering lag |
| `test_kinematic_sim_node.py` | the kinematic backend tick by tick with real CAN frames: speed, turning, holds, teleport, `/clock`, odom, GNSS |
| `test_sim_gnss.py` | antenna placement, heading, payloads, dropouts, noise, the real-feed model, dead zones and faults |
| `test_octane_emulator.py` | the emulated Octane server: auth, join, events, a wrong key |
| `test_beacon_node_checks.py` | [[beacon_node]] with its feed checks, fed by the simulated GNSS |
| `test_octane_logger_emulator.py` | [[octane_logger]] end to end against the emulator |
| `test_carla_geo.py` | map ⇄ WGS84 ⇄ CARLA conversions against reference values |
| `test_carla_lidar.py` | the LiDAR attributes and point packing |
| `test_route_metrics.py` | the route metrics on synthetic runs |
| `test_gnss_bench.py` | the GNSS bench scoring |
| `test_flake8.py`, `test_pep257.py` | code and docstring style |
| `test_copyright.py` | license header, skipped until the files carry one |

</details>

```bash
colcon build --packages-up-to nift_carla
colcon test --packages-select nift_carla && colcon test-result --verbose
```
