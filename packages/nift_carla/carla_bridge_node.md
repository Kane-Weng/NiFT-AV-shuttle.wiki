# carla_bridge_node

> Connects the unchanged NiFT stack to a CARLA server: it owns the simulated world and its clock, drives the ego vehicle from the stack's CAN frames, and serves the GNSS and LiDAR the way the shuttle's hardware does. Package: [[nift_carla]]. Code: [`nift_carla/carla_bridge_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_bridge_node.py)

## 1. Functionality

A simulator is only useful if it tests the code that drives the shuttle. So the bridge replaces the hardware, not the software. On the shuttle, the stack talks to a drive-by-wire ECU over CAN, to the Octane server for its two GNSS antennas, and to a LiDAR. `carla_bridge_node` plays all three inside a CARLA world.

- **Commands.** [[trajectory_controller]] sends the same `0x101` drive and `0x100` E-stop frames on `/to_can_bus` that it sends to the real ECU. A virtual ECU decodes them with the protocol code in `nift_common`, which [[dbw_interface]] also uses.
- **GNSS.** The bridge computes both antenna positions from the ego pose and serves them through an emulator of the Octane server. [[beacon_node]] connects to it and runs its real code, handshake and stale gate included.
- **LiDAR.** A CARLA ray-cast sensor sits at the shuttle's LiDAR mount and is published on `/scan` for [[lidar_node]].

No node in the stack has a simulation branch. Only launch settings differ, such as the Octane URL and `use_sim_time`.

The bridge also owns time. It runs CARLA in synchronous mode, steps the world itself, and publishes `/clock`, so every node runs on simulated time. [[CARLA]] explains the server, synchronous mode and why only one client may tick.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_bridge_node-interfaces-dark.svg">
  <img alt="carla_bridge_node takes CAN frames from the stack, drives CARLA and serves the sensors" src="images/diagrams/carla_bridge_node-interfaces-light.svg">
</picture>

GNSS is not a ROS topic here, as on the shuttle. It leaves the bridge as socket.io events, and [[beacon_node]] turns it into `/gnss/*`. The bridge publishes no TF either. `robot_state_publisher` provides the sensor frames from the URDF, and [[shuttle_tf_node]] computes `map → base_link` from `/gnss/*`, exactly as on the shuttle.

<details>
<summary>All inputs and outputs, with one consistent example</summary>

The examples describe one moment. The shuttle drives south at map (100.9, 140.2) at pedal 70, straight ahead.

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/to_can_bus` (in) | `0x101 [1, 0, 70, 220, 5]` | FORWARD, brake 0, pedal 70, steer bytes 1500 = 0°. 20 Hz from the controller | `can_msgs/Frame` |
| `/to_can_bus` (in) | `0x100 [1]` | E-stop requested. Latches until a power cycle | `can_msgs/Frame` |
| `/initialpose` (in) | `x 100.9, y 160.0, yaw −1.61` | Teleport the ego to this map pose, at rest | `geometry_msgs/PoseWithCovarianceStamped` |
| Octane `beacon_update` (out) | `id SIM-FRONT, lat 42.30175, lon −83.69749, heading 182, velocity 1.61` | Front antenna. Velocity in knots (0.83 m/s), like the real feed. 20 Hz per antenna | socket.io event |
| `/scan` (out) | `1,312 points, frame velodyne` | One 180° sweep of 8 channels. 10 Hz, RELIABLE | `sensor_msgs/PointCloud2` |
| `/ackermann_like_controller/odom` (out) | `x 100.9, y 140.2, yaw −1.61, v 0.83` | Ground truth of `base_link` in `map`, for evaluation tools only. 20 Hz | `nav_msgs/Odometry` |
| `/clock` (out) | `612.35` | Sim seconds. Advances 0.05 s per tick | `rosgraph_msgs/Clock` |
| `/carla/dbw_state` (out) | `{"mode": "active", "plant": "drive", "v_cmd": 0.83, ...}` | Virtual ECU and plant state as JSON, every tick. Nothing in the stack reads it | `std_msgs/String` |
| `/carla/gps_health` (out) | `true` | False while a simulated dropout or dead zone is active | `std_msgs/Bool` |
| `/carla/gnss_fault` (out) | `{"t": 48.2, "edge": "start", "kind": "dropout", "antenna": "both", ...}` | A scheduled GNSS fault starts or ends | `std_msgs/String` |
| `/carla/dbw_power_cycle` (service) | `std_srvs/Trigger` | Key off and on. Clears the E-stop latch | service |
| `/diagnostics` (out) | `CARLA Bridge: OK, Connected, driving (CAN)` | Connection, tick time, real-time factor, CAN counters, collisions | `diagnostic_msgs/DiagnosticArray` |

</details>

## 3. Design

The ROS callbacks only store state under a lock. A dedicated tick thread makes every CARLA call, so a slow server never blocks a callback.

### 3.1 One tick

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_bridge_node-tick-dark.svg">
  <img alt="One tick of the bridge, from the command to the published sensors" src="images/diagrams/carla_bridge_node-tick-light.svg">
</picture>

Each tick advances the world by `fixed_delta_seconds` (0.05 s, so 20 Hz of sim time) ([`_tick_once`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_bridge_node.py)).

1. **Sync.** With `lockstep: true`, the tick waits until the controller's frame for the last published `/clock` has arrived. The controller stamps its frames with sim time, so the bridge can tell. Every run then sees the same command timing, whatever the machine load. The wait is capped and only happens while the ECU is active.
2. **Command.** The virtual ECU turns the newest frames into pedal, brake and steering. The shuttle plant turns pedal and brake into a speed. The bridge applies the steering through CARLA's `VehicleControl` and sets the longitudinal speed with `set_target_velocity`. The tyres, the steering and the road stay with CARLA's physics.
3. **Physics.** `world.tick()` steps the server. The server splits the step into substeps of at most 10 ms for stable physics.
4. **Sense.** The bridge reads the ego pose, moves it to `base_link`, and produces the GNSS fixes, the ground-truth odometry and, every second tick, the LiDAR sweep.
5. **Publish.** `/clock` goes out after the sensor data of that time. Then teleports are applied, and the loop sleeps to keep `time_factor` (1 is real time, 0 is as fast as possible).

Sim time is counted in whole steps from the first frame, because CARLA's floating point `elapsed_seconds` drifts enough to make a 20 Hz timer skip a beat.

### 3.2 The virtual ECU

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_bridge_node-ecu-dark.svg">
  <img alt="The four modes of the virtual ECU" src="images/diagrams/carla_bridge_node-ecu-light.svg">
</picture>

[`carla_dbw.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_dbw.py) plays the shuttle's drive-by-wire unit, and it has no CARLA or ROS code, so it is unit-tested on its own. It follows the rules of the real ECU, as described in [[Drive-by-Wire]].

- **No command, timeout or E-stop** mean hold, with full brake and hand brake.
- **Active** means the last `0x101` is at most `dbw.cmd_timeout_s` (0.5 s) old. The brake wins over the pedal, and NEUTRAL ignores the pedal.
- **The E-stop latches.** Only the `/carla/dbw_power_cycle` service releases it, as only a power cycle does on the shuttle. Bad frames are counted and dropped.

> [!NOTE]
> **The steering map.** CARLA turns the inner front wheel to the commanded angle, and a stock car has a different wheelbase from the shuttle. With `dbw.steer_map` on, the ECU converts each command into the inner-wheel angle that puts the ego on the shuttle's turning circle, 7.77 m at full lock. On the shuttle's own CARLA model the map is close to identity. On a stock car it makes the turns match.

### 3.3 The shuttle plant

With `dbw.plant: shuttle` (the default), pedal and brake don't go to CARLA's engine model. They go through [`shuttle_plant.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/shuttle_plant.py), a speed model fitted to a test of the real shuttle. The pedal is a speed command, the brake a deceleration, and both arrive after a dead time. [[kinematic_sim_node]] uses the same plant and explains it in detail. In the hold modes the plant steps aside and CARLA's own brake holds the ego. With `dbw.plant: carla`, pedal and brake drive CARLA's powertrain instead, reshaped by the `vehicle.*` parameters.

The plant re-syncs to the measured speed when the two disagree by more than 0.2 m/s, for example after a collision.

### 3.4 GNSS and the Octane emulator

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_bridge_node-gnss-dark.svg">
  <img alt="From the ego pose to beacon_update events on the Octane emulator" src="images/diagrams/carla_bridge_node-gnss-light.svg">
</picture>

The bridge computes the fixes itself, because CARLA's GNSS sensor uses a Mercator approximation. It places the two antennas at ±`antenna_offset_x` from `base_link` along the heading and converts them to latitude and longitude through the map's OpenDRIVE georeference ([`carla_geo.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_geo.py)). The CARLA frame, the WGS-84 frame and our `map` frame are covered in [[CARLA]] and [[Coordinate Frames and TF2]].

[`sim_gnss.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/sim_gnss.py) then decides what Octane would deliver. By default it is an ideal feed, both antennas every tick. It can also add noise, periodic dropouts and dead zones, play the real feed as measured on the shuttle (10 Hz positions, jittered relay, gaps and late deliveries), or run a scheduled fault scenario such as a jump, a frozen antenna or swapped antennas. The model is shared with [[kinematic_sim_node]].

[`octane_emulator.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/octane_emulator.py) is a small socket.io server on `127.0.0.1`. It answers `auth` with `auth_ok` when the key matches, joins clients to their channels, and emits one `beacon_update` per antenna in Octane's published schema, stamped with sim time and with the speed in knots. The IDs `SIM-FRONT` and `SIM-REAR` are on purpose, so a sim client pointed at the real server matches nothing.

### 3.5 LiDAR

CARLA's `sensor.lidar.ray_cast` matches the shuttle's LiDAR pattern, 8 channels by 180 samples over 180° ([`carla_lidar.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_lidar.py)). Each tick yields one full sweep. The bridge flips CARLA's left-handed y axis and publishes every second sweep on `/scan`.

### 3.6 Spawning and teleporting

The ego spawns at a map pose, a latitude and longitude, or one of CARLA's spawn points (`spawn.mode`). The bridge finds the ground with a ray cast, measures the wheelbase and track of the spawned vehicle, and powers on a fresh ECU. A teleport from `/initialpose` freezes physics, moves the ego and turns physics back on. That rebuilds the wheels, so the bridge applies its steering limit again and checks it.

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_bridge_node-lifecycle-dark.svg">
  <img alt="The tick thread connects, spawns, ticks and recovers from server errors" src="images/diagrams/carla_bridge_node-lifecycle-light.svg">
</picture>

All parameters are in [`config/carla_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/carla_params.yaml), under `carla_bridge`. The shuttle's facts (mass, steering limit, governor, sensor mounts) default to `nift_common/vehicle.yaml`, which the URDF also loads, so the sensors sit where the TF tree says they are. The map origin defaults to `nift_common/site.py`.

<details>
<summary>The main parameters, by group</summary>

| Group | Name | Default | Meaning |
|---|---|---|---|
| Connection | `carla_host`, `carla_port` | `localhost`, 2000 | Where the server listens |
| | `carla_timeout_s` | 120 s in the YAML | RPC timeout while connecting and loading the map |
| | `carla_tick_timeout_s` | 10 s | RPC timeout once running, so a stuck tick raises instead of hanging |
| | `map_name`, `load_map` | `McityMap_Main`, true | The world to load if another one is up |
| | `reconnect_period_s` | 2 s | Wait before reconnecting after an RPC error |
| Time | `fixed_delta_seconds` | 0.05 s | Sim time per tick |
| | `max_substeps`, `max_substep_delta` | 10, 0.01 s | Physics substepping inside one tick |
| | `time_factor` | 1.0 | 1 = real time, 0 = as fast as possible |
| | `lockstep`, `lockstep_timeout_s` | true, 0.1 s | Wait for the controller's frame for the last `/clock` |
| Ego | `ego_blueprint` | `vehicle.nift.shuttle` | The CARLA vehicle. See Failure modes |
| | `spawn.mode` and `spawn.*` | `map`, a straight lane | Spawn pose. Launch files override it from the scenario |
| | `vehicle.mass`, `vehicle.max_steer_angle_deg` | from `vehicle.yaml` | Physics overrides |
| | `vehicle.engine_torque_nm` and others | shaped values | CARLA powertrain, used only with `dbw.plant: carla` and for holds |
| ECU | `dbw.cmd_timeout_s` | 0.5 s | Command watchdog |
| | `dbw.steer_sign` | −1 | CAN positive is left, CARLA positive is right |
| | `dbw.plant` | `shuttle` | `shuttle` = fitted speed model, `carla` = CARLA's powertrain |
| | `dbw.steer_map` | true | Steer the ego on the shuttle's turning circle |
| Plant | `plant.pedal_map`, `plant.a_lim`, `plant.tau`, `plant.t_eng`, `plant.cmd_delay`, `plant.brake_*` | the shuttle fit | See [[kinematic_sim_node]] |
| Sensors | `antenna_offset_x`, `antenna_z`, `base_link_height`, `lidar.x/y/z/pitch_deg` | from `vehicle.yaml` | Sensor mounts |
| | `lidar.*` | 8 × 180, 12 m | LiDAR pattern, range, noise, `publish_divider` 2 |
| GNSS | `gps.rate_divider` | 1 | Fix every tick |
| | `gps.noise_stddev_m`, `gps.noise_heading` | 0, false | Gaussian noise |
| | `gps.dropout_period_s`, `gps.dropout_duration_s` | 0, 0 | Periodic dropouts |
| | `gps.feed.enabled` and `gps.feed.*` | false | The measured real feed model |
| | `gps.dead_zones`, `gps.faults` | none | Dead-zone boxes and scheduled faults |
| Octane | `octane.port`, `octane.api_key`, `octane.namespace` | 8765, `sim`, `/octane` | The emulator. The launch passes the same values to `beacon_node` |
| | `octane.front_id`, `octane.rear_id` | `SIM-FRONT`, `SIM-REAR` | Beacon IDs |
| Topics | `can_topic`, `odom_topic`, `scan_topic`, frames | as in Interfaces | Names |

</details>

## 5. Failure modes and health

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_bridge_node-config-dark.svg">
  <img alt="Where each parameter group acts" src="images/diagrams/carla_bridge_node-config-light.svg">
</picture>

The tick thread recovers from server trouble on its own. An RPC error or a timeout puts the world back in asynchronous mode, destroys the ego and its sensors, waits `reconnect_period_s`, then connects and spawns again. A programming error stops the node instead of looping.

On <kbd>Ctrl</kbd>+<kbd>C</kbd>, the node switches the world back to asynchronous mode first, because in synchronous mode each `destroy()` waits for a tick nobody sends. Then it destroys its actors, with a fresh client if the tick thread is stuck.

<details>
<summary>Failure cases and what you see</summary>

| Problem | What the node does | What you see |
|---|---|---|
| Server not up or map loading | Retries every `reconnect_period_s` | Diagnostics ERROR `Not connected to CARLA` |
| `ego_blueprint` not on the server | Raises on spawn, retries | Log `ego blueprint ... not found on server` |
| Octane port already taken | Raises at start | The node exits. Another sim is probably running |
| No `0x101` frames | ECU holds the brake | Diagnostics OK `no CAN command, holding brake`, `/carla/dbw_state` mode `no_command` |
| Controller stops sending | ECU times out after 0.5 s and holds | Mode `timeout`. With lockstep, about ten capped waits, then free running |
| E-stop frame | ECU latches | Diagnostics WARN `E-stop latched`. Call `/carla/dbw_power_cycle` |
| Collision | Counts it | Log `COLLISION with ...`, count in diagnostics |
| Steering limit lost after a teleport | Applies physics again | Log error if the limit still differs |
| Simulated GNSS dropout | Sends no `beacon_update` | `/carla/gps_health` false, `beacon_node` stale gate closes |

</details>

> [!WARNING]
> The default ego, `vehicle.nift.shuttle`, exists only on a CARLA server built from source with the shuttle's 3D model, which is not in this repository. On the stock image, set `ego_blueprint:=vehicle.nissan.micra`. The steering map then makes the Micra turn on the shuttle's circle, and the shuttle plant gives it the shuttle's speed response.

## 6. Running and testing

The server must be running first. [[nift_carla]] covers the Docker images.

```bash
ros2 launch nift_carla carla_bridge.launch.py                  # bridge only, server on localhost
ros2 launch nift_bringup system.launch.py profile:=sim         # bridge plus the whole stack
ros2 topic hz /clock /scan /ackermann_like_controller/odom     # 20, 10 and 20 Hz
ros2 topic echo --once /carla/dbw_state --field data           # "no_command", holding the brake
ros2 service call /carla/dbw_power_cycle std_srvs/srv/Trigger  # release a latched E-stop
```

The ECU, plant, coordinates, LiDAR packing, GNSS model and emulator are unit-tested without a server (`test/test_carla_dbw.py` and its neighbours). `carla_smoke_test` and `carla_step_response` ([[carla_tools]]) check a live server.

## 7. Background

- [[CARLA]] explains the server, synchronous mode, maps and the digital twin.
- [[Drive-by-Wire]] and [[CAN Bus]] describe the ECU and the frames it reads.
- [[GNSS RTK]] covers Octane and the two-antenna heading.
- [[Coordinate Frames and TF2]] covers the `map` frame.
