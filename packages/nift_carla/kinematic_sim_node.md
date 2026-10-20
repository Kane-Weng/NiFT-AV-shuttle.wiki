# kinematic_sim_node

> Plays the shuttle for the NiFT stack on any machine, without CARLA or a GPU: the same CAN, GNSS and clock contract as the CARLA bridge, with a fitted speed model and a kinematic bicycle in place of a physics engine. Package: [[nift_carla]]. Code: [`nift_carla/kinematic_sim_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/kinematic_sim_node.py)

## 1. Functionality

CARLA needs a strong NVIDIA GPU and minutes to start. Most control work doesn't need photorealism. It needs a vehicle that answers CAN frames with the shuttle's speed and turning, and GNSS fixes that arrive the way Octane sends them. `kinematic_sim_node` gives that in plain Python, on a laptop, in seconds.

It serves the contract of [[carla_bridge_node]] minus the LiDAR. [[trajectory_controller]] sends its real CAN frames, [[beacon_node]] connects to the same Octane emulator, and every node runs on the simulator's `/clock`. Three of its four steps are the same code as the bridge's: the virtual ECU, the shuttle plant and the GNSS model. Only the pose integration is different.

The vehicle model ([`kinematic_model.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/kinematic_model.py) and [`shuttle_plant.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/shuttle_plant.py)) has no ROS or CARLA inside. So it is unit-tested on its own, and a browser playground can run it too.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/kinematic_sim_node-interfaces-dark.svg">
  <img alt="kinematic_sim_node plays the shuttle without CARLA: CAN in, GNSS and ground truth out" src="images/diagrams/kinematic_sim_node-interfaces-light.svg">
</picture>

The names are the bridge's, so tools work with either backend. There is no `/scan`, so [[lidar_node]] and the safety filter can't run here.

<details>
<summary>All inputs and outputs, with one consistent example</summary>

The shuttle drives south at map (100.9, 140.2) at pedal 70, straight ahead.

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/to_can_bus` (in) | `0x101 [1, 0, 70, 220, 5]` | FORWARD, brake 0, pedal 70, steering 0°. Pedal 70 asks for 0.83 m/s | `can_msgs/Frame` |
| `/to_can_bus` (in) | `0x100 [1]` | E-stop requested. Latches | `can_msgs/Frame` |
| `/initialpose` (in) | `x 100.9, y 160.0, yaw −1.61` | Teleport, at rest, plant reset | `geometry_msgs/PoseWithCovarianceStamped` |
| Octane `beacon_update` (out) | `id SIM-FRONT, lat 42.30175, lon −83.69749, velocity 1.61` | Front antenna, speed in knots. 20 Hz per antenna | socket.io event |
| `/ackermann_like_controller/odom` (out) | `x 100.9, y 140.2, yaw −1.61, v 0.83, yaw rate 0` | Ground truth of `base_link` in `map`. 20 Hz | `nav_msgs/Odometry` |
| `/clock` (out) | `612.35` | Sim seconds. Starts at 1 s, 0.05 s per tick | `rosgraph_msgs/Clock` |
| `/carla/dbw_state` (out) | `{"mode": "active", "plant": "drive", "v_cmd": 0.83, "applied": {"wheel_deg": 0.0, ...}}` | ECU, plant and wheel state, every tick | `std_msgs/String` |
| `/carla/gps_health`, `/carla/gnss_fault` (out) | `true` | As on the bridge | `std_msgs/Bool`, `std_msgs/String` |
| `/carla/dbw_power_cycle` (service) | `std_srvs/Trigger` | Clears the E-stop latch | service |
| `/diagnostics` (out) | `Kinematic sim: OK, Running, driving (CAN)` | Sim time, real-time factor, ECU mode, CAN counters | `diagnostic_msgs/DiagnosticArray` |

</details>

## 3. Design

### 3.1 One tick

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/kinematic_sim_node-tick-dark.svg">
  <img alt="One tick: the same ECU, plant and GNSS code as the bridge, with a bicycle model in place of CARLA" src="images/diagrams/kinematic_sim_node-tick-light.svg">
</picture>

Every `fixed_delta_seconds` (0.05 s of sim time), the tick thread runs the same order as the bridge ([`_tick_once`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/kinematic_sim_node.py)). The optional lockstep wait comes first. Then the virtual ECU decodes the newest CAN frames into pedal, brake, gear and a front-wheel angle. The plant turns pedal and brake into a speed. The bicycle model moves the shuttle for one step at that speed and wheel angle. Then the node sends the GNSS fixes, publishes the odometry and `/clock`, and applies any teleports. Sim time starts at 1 s, because many ROS APIs read a zero stamp as "unset".

<details>
<summary>The lockstep wait and the first frame</summary>

With `lockstep` on, the tick waits for the controller's `0x101` frame for the last `/clock`, for at most `lockstep_timeout_s` (0.1 s) of wall time ([`_lockstep_wait`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/kinematic_sim_node.py)). Like the bridge, it waits while the virtual ECU is active. Unlike the bridge, it also waits before the first frame since power-on, as long as some node publishes on the CAN topic. [[trajectory_controller]] sends nothing while it is idle at startup, so its first frame used to race the next tick. In 3 of 23 ROS reference runs of the [[Web Playground]], that frame moved the shuttle one tick late, which shifts a whole run by about 10 cm. Now the first frame is waited for like every other.

The cost is that each tick waits out the cap until that frame arrives, so the sim runs at half real time before navigation starts. The diagnostics count these ticks apart from the normal waits. After a watchdog timeout or an E-stop the node doesn't wait, so a controller that went quiet doesn't slow the sim down for good.

</details>

The ECU here runs without the steering map and with the CAN sign. A command of +10° is a front wheel at +10° (left), because this model already has the shuttle's geometry.

### 3.2 Speed: the shuttle plant

The shuttle's motor controller doesn't behave like a car engine. A test of the real shuttle showed that the pedal count is a **speed command**, not a torque. Each count gives a steady speed, and the motor loop drives toward it. With the pedal at 0 and the brake off, the shuttle creeps at about 0.46 m/s instead of coasting to a stop.

| Pedal count | 0 | 40 | 70 | 100 | 140 |
|---|---|---|---|---|---|
| Steady speed (m/s) | 0.46 | 0.635 | 0.83 | 1.035 | 1.275 |

Between the points the map is linear, above them it extends the last slope, up to the governor (`max_speed`, 11 mph). The motor loop follows that target $`v_{cmd}`$ as a first-order lag with a rate limit, in both directions:

$`\displaystyle \dot{v} = \mathrm{clip}\left( \frac{v_{cmd} - v}{\tau},\ -a_{lim},\ a_{lim} \right), \qquad \tau = 0.6\ \mathrm{s}, \quad a_{lim} = 0.6\ \mathrm{m/s^2}`$

The **brake** is a deceleration that hardly depends on the count. It saturates from count 40 (`brake_full`) and gets a little weaker at speed:

$`\displaystyle a_{brake} = \max\left( a_0 + k_v v,\ a_{min} \right) \cdot \min\left( \frac{b}{b_{full}},\ 1 \right), \qquad a_0 = 0.72,\ k_v = -0.15,\ a_{min} = 0.3`$

Two delays complete the picture. Every command takes effect after a **dead time** of 0.45 s (`cmd_delay`), pedal and brake alike. And from standstill the drive **engages** only 1.7 s after the brake is released (`t_eng`), whatever the pedal. Stopping under the brake disengages it again.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/kinematic_sim_node-plant-dark.svg">
  <img alt="The drive states of the shuttle plant" src="images/diagrams/kinematic_sim_node-plant-light.svg">
</picture>

The state appears in `/carla/dbw_state` as `plant`. Drive also covers `creep` (pedal 0) and `neutral` (no drive).

When the ECU holds (no command yet, watchdog timeout or E-stop), the node feeds the plant a full-brake command. So a hold has the shuttle's real dead time and braking. An E-stop at 1.0 m/s stops in about 1.3 m.

> [!NOTE]
> **Not modelled.** The plant leaves out the slope of the road (the fit was on a slight uphill), a small upward drift of the steady speed, and the harder braking seen in two abort stops. The parameters are all in `plant.*`, so a new test can be fitted without code changes.

### 3.3 Motion: the kinematic bicycle

A kinematic bicycle model squeezes the two front wheels into one steered wheel and the two rear wheels into one fixed wheel, a wheelbase $`L`$ apart. It assumes the wheels roll without slipping sideways. Then the rear-axle centre always moves along the vehicle's heading $`\psi`$, and the vehicle turns about a point on the rear axle line. With speed $`v`$ and front-wheel angle $`\delta`$:

$`\displaystyle \dot{x} = v \cos\psi, \qquad \dot{y} = v \sin\psi, \qquad \dot{\psi} = \frac{v \tan\delta}{L}`$

So the path curvature is $`\kappa = \tan\delta / L`$, and the turning radius is $`R = L / \tan\delta`$. With the shuttle's $`L = 2.082`$ m and full lock of 15°, that is 7.77 m, the shuttle's real turning radius.

Speed and wheel angle are held constant over a tick, so the rear axle moves on an exact circular arc. With $`\Delta\psi = \kappa v \Delta t`$:

$`\displaystyle x_{k+1} = x_k + \frac{\sin(\psi_k + \Delta\psi) - \sin\psi_k}{\kappa}, \qquad y_{k+1} = y_k - \frac{\cos(\psi_k + \Delta\psi) - \cos\psi_k}{\kappa}`$

Because the arc is exact, the turning radius doesn't depend on the tick length. The model integrates the rear axle but reports `base_link`, at mid-wheelbase $`L/2`$ ahead.

The wheel follows the command at once, clipped to ±15°. The shuttle's steering response hasn't been measured yet, so the model has two optional terms, both off by default. `steer.tau_s` adds a first-order lag, applied exactly for a command held over the tick, and `steer.rate_deg_s` limits how fast the wheel turns.

> [!IMPORTANT]
> **What the bicycle leaves out.** Tyre slip, load transfer, steering lag and terrain. The world is flat, `z = 0`. At the shuttle's speeds slip is small, and the comparison below shows it. For aggressive turns, for anything with perception, and for obstacles, confirm in CARLA or on the shuttle.

### 3.4 GNSS and time

The node uses the bridge's [`sim_gnss.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/sim_gnss.py) model and Octane emulator, so noise, dropouts, the real feed model and the fault scenarios all work here.

With `time_factor` above 1 the sim runs faster than real time. Runs at 1, 3, 5 and 10 give the same route metrics. Don't use 0 (as fast as possible). The clock then outruns the Octane socket, the stale gate in [[beacon_node]] closes, and `/start_navigation` is refused for lack of fresh GNSS.

### 3.5 How it compares with CARLA

| | CARLA backend | Kinematic backend |
|---|---|---|
| Speed response | Shuttle plant | Same code |
| CAN path, watchdog, E-stop latch | Virtual ECU | Same code |
| GNSS and Octane | `sim_gnss.py` and the emulator | Same code |
| Lateral motion | PhysX tyres on the shuttle's body | Kinematic bicycle, no slip, instant steering |
| Hold | CARLA's brake, about 7 m/s² | Full brake through the plant, dead time included |
| World | The digital twin, terrain, obstacles | Flat and empty. Scenario obstacles are ignored |
| LiDAR and safety filter | Yes | No |
| Needs | CARLA server, NVIDIA GPU of 6 GB or more | Nothing beyond the build |

On the same tests, speed and stopping metrics agreed within 0.05 m/s and 0.5 m, turning circles came out at exactly $`L / \tan\delta`$, and the cross-track error on five test routes agreed within a few centimetres.

<details>
<summary>Route results on both backends</summary>

Cross-track error against ground truth, root mean square and maximum, with the same controller and routing on both.

| Route | CARLA | Kinematic |
|---|---|---|
| 01 long straight (229 m) | 0.14 / 0.18 m | 0.13 / 0.14 m |
| 02 straight north (199 m) | 0.13 / 0.15 m | 0.13 / 0.15 m |
| 03 left turn (86 m) | 0.16 / 0.28 m | 0.18 / 0.33 m |
| 04 right turn (98 m) | 0.24 / 0.79 m | 0.21 / 0.73 m |
| 05 block loop (211 m) | 0.25 / 0.78 m | 0.24 / 0.78 m |

The two holds differ by design. An E-stop from 1.0 m/s stops in about 1.3 m here, against about 0.1 m with CARLA's hold.

</details>

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/kinematic_sim_node-config-dark.svg">
  <img alt="Where each parameter group acts" src="images/diagrams/kinematic_sim_node-config-light.svg">
</picture>

The node reads the bridge's section of [`config/carla_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/carla_params.yaml), with the same names and defaults, and ignores the CARLA-only keys. So the plant, GNSS and Octane settings exist once for both backends. Spawning works by map pose or by latitude and longitude. CARLA's spawn points need CARLA. The wheelbase and steering limit come from `nift_common/vehicle.yaml`.

<details>
<summary>The parameters this node declares</summary>

| Group | Name | Default | Meaning |
|---|---|---|---|
| Time | `fixed_delta_seconds` | 0.05 s | Sim time per tick |
| | `time_factor` | 1.0 | 1 = real time. Up to 10 tested. Not 0 |
| | `lockstep`, `lockstep_timeout_s` | true in the YAML, 0.1 s | Wait for the controller's frame for the last `/clock`, also for its first frame |
| Spawn | `spawn.mode` | `map` | `map` or `geo` |
| | `spawn.x`, `spawn.y`, `spawn.yaw` | a straight lane | Map pose of `base_link` |
| | `spawn.lat`, `spawn.lon`, `spawn.heading_deg` | 0 | Geo spawn, compass heading |
| ECU | `dbw.cmd_timeout_s` | 0.5 s | Command watchdog |
| Plant | `plant.pedal_map` | the table above | Count, m/s pairs |
| | `plant.a_lim`, `plant.tau` | 0.6 m/s², 0.6 s | Motor loop |
| | `plant.cmd_delay`, `plant.t_eng` | 0.45 s, 1.7 s | Dead time, engagement |
| | `plant.brake_a0`, `plant.brake_k_v`, `plant.brake_a_min`, `plant.brake_full` | 0.72, −0.15, 0.3, 40 | Brake model |
| | `plant.max_speed` | 4.92 m/s | Governor |
| Steering | `steer.tau_s`, `steer.rate_deg_s` | 0, 0 | Wheel lag and rate limit. 0 = instant |
| GNSS | `antenna_offset_x`, `antenna_z`, `base_link_height` | from `vehicle.yaml` | Antenna mounts |
| | `gps.*` | ideal feed | Noise, dropouts, feed model, dead zones, faults, as on the bridge |
| Octane | `octane.port`, `octane.api_key`, `octane.front_id`, `octane.rear_id` | 8765, `sim`, `SIM-FRONT`, `SIM-REAR` | Emulator |
| Topics | `can_topic`, `odom_topic`, `odom_frame`, `base_frame` | as in Interfaces | Names |

</details>

## 5. Failure modes and health

The node reports under the hardware ID `kinematic_sim`. It has no server to lose, so most failures come from the stack around it.

<details>
<summary>Failure cases and what you see</summary>

| Problem | What the node does | What you see |
|---|---|---|
| Octane port already taken | Raises at start | The node exits. Another sim is probably running |
| `plant.pedal_map` malformed | Raises at start | `plant.pedal_map must be [count, m/s, ...]` |
| `spawn.mode: carla_index` | Raises at start | It needs CARLA |
| No `0x101` frames | Holds with a full-brake command | Diagnostics OK `no CAN command, holding brake` |
| E-stop frame | ECU latches, plant brakes | Diagnostics WARN `E-stop latched` |
| `time_factor: 0` | Runs as fast as it can | `beacon_node` goes stale, navigation refused |
| A tick raises | Logs a fatal error and stops | The node exits |

</details>

## 6. Running and testing

```bash
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic          # full stack minus perception
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic_path     # a static path instead of routing
ros2 launch nift_carla kinematic_sim.launch.py time_factor:=5             # the simulator alone, 5 times real time
ros2 run nift_carla sim_route_run 04 --time-factor 5 --plot               # one test route, measured
```

`test_kinematic_model.py` checks the turning radius, the exact arc and the steering lag. `test_shuttle_plant.py` checks the pedal map, the motor loop, the dead time, the engagement and the brake against the fit. `test_kinematic_sim_node.py` runs the node in-process and drives it with CAN frames.

## 7. Background

- [[CARLA]] for the other backend and for sim time.
- [[Drive-by-Wire]] for the ECU rules the virtual ECU follows.
- [[GNSS RTK]] for the antennas and Octane.
- [[Pure Pursuit]] uses the same bicycle model to steer.
