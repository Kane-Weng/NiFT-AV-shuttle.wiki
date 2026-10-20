# trajectory_controller

> Follows the planned path: it steers with Pure Pursuit, limits the speed with a safety filter, controls the speed with ADRC and sends the result to the shuttle as CAN frames. Package: [[nift_control]]. Code: [`trajectory_controller.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/trajectory_controller.py)

## 1. Functionality

A path is only a list of points. Something has to turn it into a steering angle and a pedal level, many times per second, while the shuttle drifts off the line, the road slopes and people walk in front of it. That is the job of `trajectory_controller`, the last node before the vehicle.

It splits the problem in two. **Lateral control** decides the steering angle that brings the shuttle back onto the path. **Longitudinal control** decides how hard to press the pedal or the brake to hold a target speed. Between the two sits a **safety filter**, which lowers the target speed (and for one filter, bends the steering) when an obstacle is ahead.

The node also guards the vehicle. It has five modes. It refuses to start when its inputs are stale, and it brakes to a safe stop when GNSS, the localization or perception goes silent while it drives. It always drives through CAN frames. In simulation the CARLA bridge's virtual ECU decodes the same frames, so CARLA runs the code that drives the shuttle.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/trajectory_controller-interfaces-dark.svg">
  <img alt="trajectory_controller reads the path, pose, speed, obstacles and operator commands, and sends CAN frames" src="images/diagrams/trajectory_controller-interfaces-light.svg">
</picture>

The path comes from [[waypoint_node]], the pose from the TF `map → base_link` that [[shuttle_tf_node]] broadcasts, the speed from [[beacon_node]] and the obstacles from [[lidar_node]]. With `localization_source: filter`, [[localization_node]] provides the TF instead, and the node also reads its status and odometry. An operator drives the modes through five `std_srvs/Trigger` services and steers by hand on `/teleop_cmd_vel`, from the [[nift_web]] dashboard or the RViz NavPanel ([[nift_rviz_plugins]]).

<details>
<summary><b>Topics, with one example message each</b></summary>

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/planned_path` (in) | 120 poses, last one at x 38.0, y −12.5 | the route to follow, in `map`. Fewer than 2 poses clears it | `nav_msgs/Path` (transient local) |
| TF `map → base_link` (in) | x 12.4, y −3.1, yaw 0.52 rad | where the shuttle is now | TF |
| `/gnss/vel` (in) | `twist.linear.x 2.10` | moving at 2.1 m/s. Only the size counts | `geometry_msgs/TwistStamped` |
| `/obstacles` (in) | one polygon, 4 corners, 6.2 m ahead | something in front, in `base_link`. An empty polygon means clear | `geometry_msgs/PolygonStamped` |
| `/teleop_cmd_vel` (in) | `linear.x 1.0`, `angular.z 0.10` | in MANUAL, 1 m/s and a steering angle of 0.10 rad | `geometry_msgs/Twist` |
| `/localization/status` (in, filter only) | level WARN, `DEGRADED bridging`, `age_s 0.620` | the filter is bridging a 0.6 s GNSS gap | `diagnostic_msgs/DiagnosticStatus` |
| `/localization/odom` (in, filter only) | `twist.twist.linear.x 2.08` | the filter's speed, 2.08 m/s | `nav_msgs/Odometry` |
| `to_can_bus` (out) | id `0x101`, data `01 00 1E E2 07` | forward, no brake, pedal 30, steering +5.18° | `can_msgs/Frame` |
| `/nav_telemetry` (out) | `STATUS: NAVIGATING`, `Target V: 2.10 m/s`, `CTE: 0.32 m`, … | one block of text per path loop, for the panels | `std_msgs/String` |
| `/waypoint_target_marker` (out) | red sphere at x 17.9, y −0.6 | the Pure Pursuit lookahead point | `visualization_msgs/Marker` |
| `/diagnostics` (out) | `Trajectory Controller`, OK, `Actively following route` | mode, bridge state, filter status, input ages | `diagnostic_msgs/DiagnosticArray` |

</details>

<details>
<summary><b>The five services</b></summary>

| Service | From | Effect |
|---|---|---|
| `/start_navigation` | IDLE | AUTONOMOUS. Refused without a path, with stale GNSS or localization, with stale `/obstacles` (unless `filter_type none`), or with `lateral_enabled: false` |
| `/toggle_manual_mode` | IDLE, AUTONOMOUS, MANUAL | MANUAL, or back to IDLE from MANUAL. Entering MANUAL needs fresh GNSS or a localization status OK |
| `/safe_stop` | AUTONOMOUS, MANUAL | SAFE_STOP, as a watchdog does. Succeeds without change in SAFE_STOP and IDLE, refused in ESTOP |
| `/trigger_estop` | any | ESTOP. Sends the hardware E-stop frame `0x100` and holds full brake, latched until the node restarts |
| `/resume` | SAFE_STOP | IDLE. Refused in ESTOP |

All five answer with `success` and a message that says why a request was refused.

</details>

## 3. Design

### 3.1 Two loops

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/trajectory_controller-loops-dark.svg">
  <img alt="Two loops: the path loop plans the command, the actuation loop executes it" src="images/diagrams/trajectory_controller-loops-light.svg">
</picture>

The node runs two timers. The **path loop** (10 Hz) reads the pose from TF and runs the lateral controller, which returns a steering angle and the lookahead point. It then shapes the target speed and passes both through the safety filter. It stores the result, `v_safe` and `δ_safe`. The **actuation loop** (20 Hz) first runs the watchdogs. Then ADRC turns `v_safe` and the measured speed into a control effort `u`, the vehicle bridge turns `u` into gear, brake and pedal, and the encoder packs one `0x101` frame with the steering. The bridge and the encoder are [[dbw_interface]].

The speed loop runs twice as fast, because ADRC's observer needs a steady, quick sample rate. It assumes a fixed step of 0.05 s.

The node itself holds only ROS wiring. Each mode is a handler class in [`control_modes.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/modes/control_modes.py), and both timers call the active handler. Every mode change calls the new handler's `on_enter`.

### 3.2 Choosing the controllers and the filter

The **lateral controller** is built when a path arrives. `lateral_controller` picks [[Pure Pursuit]] (default) or the [`StanleyController`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/controllers/lateral_controllers.py), not yet tried on the shuttle. Pure Pursuit works from the rear axle. Its lookahead grows linearly with speed, from `pure_pursuit_ld_min` (4 m) at rest to `pure_pursuit_ld_max` (8 m) at `base_speed`, and it searches 20 path segments ahead of the last one it used.

The **longitudinal controller** is always [[ADRC]], with the gains from `adrc_params.yaml`. A PID controller is in the package too, but nothing selects it.

The **safety filter** comes from `filter_type`, read once at startup: `cbf` (default), `distance_stop`, `potential_field` or `none`. An unknown name falls back to `cbf` with a warning. Every filter plans its stops with the shuttle's measured braking. [[Safety Filters]] explains each one. The system launch picks `none` when perception is off, and the node then logs `SAFETY FILTER OFF`.

### 3.3 Shaping the target speed

Before the filter, the path loop lowers `base_speed` in three ways.

- **Near the goal**, inside `decel_distance`, the speed ramps down linearly to `min_crawl_speed`. Within `goal_tolerance` of the last point, measured from the rear axle, the node reports "Arrived" and goes to IDLE.
- **Off the path**, the speed drops with the cross-track error, down to half at `cte_tolerance`.
- **In a turn**, the speed drops with the steering angle, down to 60 % at full lock.

The result is clipped to the shuttle's `max_speed` from [[nift_common]], and the steering to its full lock.

### 3.4 Modes

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/trajectory_controller-modes-dark.svg">
  <img alt="The modes and the events that switch between them" src="images/diagrams/trajectory_controller-modes-light.svg">
</picture>

The node starts in IDLE and sends nothing. "stop" is `/safe_stop`, a watchdog or the collision zone.

- **IDLE** after any active mode sends neutral and full brake on every tick, so a stop never depends on one frame.
- **AUTONOMOUS** runs both loops as above.
- **MANUAL** takes speed and steering from `/teleop_cmd_vel`. The speed still goes through ADRC and the bridge, but the safety filter is bypassed. Only the collision zone check still applies.
- **SAFE_STOP** sends neutral and full brake every tick until `/resume`. It is a software stop that an operator clears.
- **ESTOP**, from `/trigger_estop`, sends the hardware E-stop frame `0x100` and full brake every tick. It latches. Restart the node, then power-cycle the shuttle.

> [!NOTE]
> **Steering in SAFE_STOP.** With `safe_stop_hold_steering` on, SAFE_STOP keeps the steering of the last frame it sent, so the shuttle brakes along the arc it was driving instead of straightening its wheels mid-turn. It is on by default with `localization_source: filter` and off with `gnss`, where the wheels go straight.

### 3.5 Watchdogs and the localization status

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/trajectory_controller-tick-dark.svg">
  <img alt="Each actuation tick checks the watchdogs before the mode handler runs" src="images/diagrams/trajectory_controller-tick-light.svg">
</picture>

A frozen input is worse than a missing one, because the node would keep driving on stale values. So each actuation tick checks the age of its inputs while driving. What counts as fresh depends on `localization_source`.

| | `gnss` (default) | `filter` |
|---|---|---|
| Pose | TF from [[shuttle_tf_node]] | TF from [[localization_node]] |
| Speed for ADRC | `/gnss/vel` | `/localization/odom` |
| SAFE_STOP when | no `/gnss/vel` for `gnss_timeout_s` | status LOST or unknown, or no status or odometry for `localization_status_timeout_s` |
| Start and MANUAL need | fresh `/gnss/vel` | status OK |
| While DEGRADED | not applicable | keeps driving, target speed capped at `degraded_speed_cap_mps` |

With `filter`, the filter can carry the pose through a short GNSS gap and reports this as DEGRADED. The node keeps driving but caps the speed, in AUTONOMOUS and in MANUAL, and counts how often the cap bit.

The **perception watchdog** applies in AUTONOMOUS with any filter except `none`. No usable `/obstacles` for `obstacle_timeout_s` means SAFE_STOP, because the filter would otherwise see an empty road. A message is usable once the node could apply it: an empty "clear" polygon, or polygons it could move into `map`. So a missing `map → base_link` also counts as perception lost.

The **collision zone** is the last line. An obstacle closer than `collision_zone_dist` triggers SAFE_STOP, in AUTONOMOUS and in MANUAL. It is checked ahead, and behind while MANUAL reverses.

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/trajectory_controller-config-dark.svg">
  <img alt="Where each parameter group acts on the two loops" src="images/diagrams/trajectory_controller-config-light.svg">
</picture>

Two files configure the node: [`planning.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/config/planning.yaml) for the path loop, the filter and the watchdogs, and [`adrc_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/config/adrc_params.yaml) for ADRC and the bridge. The system launch in [[nift_bringup]] loads both and sets `lateral_enabled`, `filter_type` and `localization_source` from the chosen profile. The shuttle's size, wheelbase, full lock and top speed come from [[nift_common]].

<details>
<summary><b>All 26 parameters</b></summary>

| Group | Parameter | Code default | `planning.yaml` | Meaning |
|---|---|---|---|---|
| Lateral | `lateral_controller` | `pure_pursuit` | `pure_pursuit` | `pure_pursuit` or `stanley`. Anything else refuses to start |
| Pure Pursuit | `pure_pursuit_ld_min`, `pure_pursuit_ld_max` | 4.0, 8.0 m | same | lookahead at rest and at `base_speed` |
| Speed shaping | `base_speed` | 3.5 m/s | same | cruising speed |
| Speed shaping | `goal_tolerance` | 1.5 m | 2.0 m | distance to the last point that counts as arrived |
| Speed shaping | `decel_distance` | 6.0 m | 10.0 m | where the ramp down to the goal begins |
| Speed shaping | `min_crawl_speed` | 0.5 m/s | same | speed at the end of the ramp |
| Speed shaping | `cte_tolerance` | 1.5 m | same | cross-track error at which the speed is halved |
| Safety filter | `filter_type` | `cbf` | `cbf` | `distance_stop`, `cbf`, `potential_field` or `none` |
| Safety filter | `min_safe_dist` | 2.0 m | same | clearance the `cbf` and `distance_stop` filters keep |
| Safety filter | `safe_dist_gain` | 1.5 s | same | `distance_stop`: extra clearance per m/s, at least the stopping distance |
| Safety filter | `brake_decel_mps2` | 0.5 m/s² | same | braking every filter plans its stops with, the weak end of the measured 0.5 to 0.65 |
| Safety filter | `brake_delay_s` | 0.7 s | same | time from a brake command until the speed reacts, the slow end of the measured 0.5 to 0.7 |
| Safety filter | `collision_zone_dist` | 0.8 m | same | obstacle this close means SAFE_STOP |
| Watchdogs | `gnss_timeout_s` | 0.3 s | not set | `gnss`: allowed age of `/gnss/vel` |
| Watchdogs | `obstacle_timeout_s` | 0.5 s | same | allowed age of a usable `/obstacles` |
| Watchdogs | `localization_source` | `gnss` | set by the launch | `gnss` or `filter` |
| Watchdogs | `localization_status_timeout_s` | 0.3 s | same | `filter`: allowed age of the status and odometry |
| Watchdogs | `degraded_speed_cap_mps` | 1.0 m/s | same | `filter`: speed cap while DEGRADED |
| Watchdogs | `degraded_cap_after_s` | 0.0 s | same | `filter`: apply the cap only after DEGRADED has lasted this long |
| Modes | `lateral_enabled` | true | set by the launch | false refuses `/start_navigation`, so only MANUAL is reachable |
| Modes | `safe_stop_hold_steering` | true with `filter`, false with `gnss` | commented out | SAFE_STOP keeps the last steering |
| ADRC | `adrc.b0` | 0.5 | `adrc_params.yaml`: 0.5 | how strongly `u` changes the speed |
| ADRC | `adrc.w_cl` | 2.0 rad/s | 2.0 | sets the gain $`K_p = 2\,\omega_{cl}`$, so the ideal loop settles in about 2 / `w_cl` s (see [[ADRC]]) |
| ADRC | `adrc.k_eso` | 5.0 | 5.0 | how much faster the observer runs than the controller |
| Bridge | `vehicle_bridge.zero_speed_tolerance` | 0.1 m/s | 0.1 | speeds within this count as zero |

</details>

[[longitudinal_test]] measures the shuttle's speed response, and its `adrc` and `tune` modes start from the same ADRC gains.

## 5. Failure modes and health

The node fails toward a stop. A stale or lost input while driving means SAFE_STOP with full brake, and a stale input at rest means a refused start. It publishes one diagnostic status, `Trajectory Controller` (hardware ID `control_stack`): ERROR in ESTOP or when AUTONOMOUS has no path, WARN in SAFE_STOP, while the filter acts, or while the localization is DEGRADED, and OK otherwise. Its values show the mode, the bridge state, the filter status, the nearest obstacle and the age of every input.

<details>
<summary><b>All failure cases</b></summary>

| Problem | What happens |
|---|---|
| No `/gnss/vel` for 0.3 s while driving (`gnss`) | SAFE_STOP. Start and MANUAL are refused while it is stale |
| Localization LOST, unknown level, or no status or odometry for 0.3 s (`filter`) | SAFE_STOP, counted in the diagnostics |
| Localization DEGRADED (`filter`) | keeps driving, speed capped. Start and MANUAL wait for OK |
| No usable `/obstacles` for 0.5 s in AUTONOMOUS | SAFE_STOP. Start is refused while stale |
| TF `map → base_link` missing | the path loop skips its step and obstacle messages are dropped, which the perception watchdog turns into SAFE_STOP |
| Obstacle ahead closer than 0.8 m | SAFE_STOP, in AUTONOMOUS and MANUAL. MANUAL also checks behind while reversing |
| `/trigger_estop` | ESTOP, latched. Start, MANUAL and `/resume` are refused until the node restarts |
| `/planned_path` with fewer than 2 poses | route cleared. AUTONOMOUS falls back to IDLE |
| Unknown `filter_type` | warning, `cbf` is used |
| Unknown `localization_source` or `lateral_controller`, a negative timeout or cap, or a bad brake setting | the node refuses to start (`ValueError`) |
| Ctrl-C during startup or spin | clean exit |

</details>

> [!WARNING]
> **Known limitations.** When a filter cuts the target speed, ADRC eases the pedal but doesn't brake, so in the playground the collision zone did the stopping. [[lidar_node]] sees only ahead, so reversing has no obstacles to check yet.

> [!CAUTION]
> Never run [[longitudinal_test]] or its tuner next to this node. Both publish on `to_can_bus` and would fight over the vehicle. The system launch's preflight check refuses to start when something already publishes there.

## 6. Running and testing

The system launch starts the node with the right parameters (see [[nift_bringup]] and [[Getting Started]]). To run it alone:

```bash
ros2 run nift_control trajectory_controller --ros-args \
  --params-file $(ros2 pkg prefix nift_control)/share/nift_control/config/planning.yaml \
  --params-file $(ros2 pkg prefix nift_control)/share/nift_control/config/adrc_params.yaml
ros2 service call /start_navigation std_srvs/srv/Trigger
```

[`test_localization_source.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/test/test_localization_source.py) and [`test_trajectory_controller.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/test/test_trajectory_controller.py) test the node itself, without DDS. It feeds messages straight into the callbacks on a controlled clock, calls the loops and services by hand and records the CAN frames.

<details>
<summary><b>What the node tests cover</b></summary>

| Area | Checks |
|---|---|
| `gnss` | it is the default, start and MANUAL need fresh `/gnss/vel`, the watchdog fires in AUTONOMOUS and MANUAL, the speed is signed by the bridge, SAFE_STOP steers 0, the localization status is ignored |
| `filter` | start and MANUAL need status OK (seven cases), LOST and unknown levels stop, silence stops, IDLE ignores it, SAFE_STOP latches until `/resume`, the speed comes from the odometry |
| DEGRADED cap | caps the target in AUTONOMOUS and MANUAL with its sign, counts each spell once and only real bites, honours the delay |
| SAFE_STOP steering | holds the last frame actually sent, from a watchdog, from MANUAL and from the path loop; steers 0 from IDLE; clips and rejects non-finite angles; the parameter overrides the default |
| `/safe_stop` | SAFE_STOP from AUTONOMOUS and MANUAL with the stop frames and Resume after it; no change in SAFE_STOP and IDLE; refused in ESTOP; `/resume` only from SAFE_STOP |
| ESTOP | `/trigger_estop` from every mode sends `0x100` with byte 1, then the stop frame, and re-sends both every tick. Nothing leaves it: not `/resume`, a start, MANUAL, a watchdog or a cleared path. It holds the steering like SAFE_STOP |
| Speed sign | negative in REVERSE and BRAKING_TO_FORWARD with both sources, and continuous from MANUAL reverse to forward |
| Obstacles | no SAFE_STOP from a stale reading after `/resume`; MANUAL checks behind while reversing and ahead both ways |
| Options | `lateral_controller` picks the tracker; bad values refuse to start; the filters get `brake_decel_mps2` and `brake_delay_s` |
| Health | diagnostics keys and the telemetry line |

</details>

```bash
colcon test --packages-select nift_control && colcon test-result --verbose
```

## 7. Background

- [[Pure Pursuit]] explains the lateral controller and its lookahead.
- [[ADRC]] explains the speed controller and its observer.
- [[Safety Filters]] explains the four filters.
- [[Drive by Wire]] and [[dbw_interface]] cover the CAN frames and the vehicle bridge.
- [[Finite State Machines]] covers the modes and the bridge's state machine.
- [[Localization Filter]] explains the status that `localization_source: filter` follows.
