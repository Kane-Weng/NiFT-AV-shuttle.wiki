# localization_node

> Fuses the two GNSS antennas, the GNSS speed and our own steering commands into the shuttle's pose, predicted to now, with a status that says how far it can be trusted. Package: [[nift_sensor]]. Code: [`nift_sensor/localization_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/localization_node.py), filter in [`nift_sensor/localization_filter.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/localization_filter.py)

## 1. Functionality

[[shuttle_tf_node]] turns each GNSS pair straight into the `map → base_link` transform. That is simple, but it has three weaknesses. Each fix is already 0.1 to 0.2 s old when it arrives, so at 3 m/s the pose lags 30 to 60 cm behind the shuttle. When the GNSS feed pauses, the transform freezes. And a single bad position goes straight into the pose.

`localization_node` replaces that direct transform with a filter. It keeps a belief of where the shuttle is, how fast it moves and how sharply it turns. Between fixes it moves that belief forward with a model of the vehicle and the steering we command. Each new fix corrects it, unless the fix is too far from where the shuttle should be. The node publishes the pose predicted to now, carries it across short GNSS gaps, and tells the controller how long it has been bridging. The filter itself is explained in [[Localization Filter]]. This page covers how the node wires it into the stack.

The node runs in one of two modes.

| Mode | TF `map → base_link` | `/localization/odom` and status | Who drives on it |
|---|---|---|---|
| `ekf` | this node, predicted to now | yes | `trajectory_controller` with `localization_source: filter` |
| `shadow` | [[shuttle_tf_node]] as before | yes | nobody, for recording the filter next to the direct transform |

The launch picks the mode. Running only `shuttle_tf_node` is the third option, called `direct`.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_node-interfaces-dark.svg">
  <img alt="localization_node fuses the GNSS feed and our own commands into a pose and a status" src="images/diagrams/localization_node-interfaces-light.svg">
</picture>

The inputs come from two places. [[beacon_node]] provides the raw feed of each antenna, the record of positions its checks dropped, and the speed. [[trajectory_controller]] provides its own drive commands on the CAN bus and its state on `/nav_telemetry`. The node uses the steering, gear and brake from those commands only while the controller is actually driving the wheels.

| Topic | Example | Reads as |
|---|---|---|
| `/gnss/raw/front` | `lat 42.30051, lon −83.69872`, status FIX | a new front position that passed the feed checks |
| `/gnss/hygiene` | `{"antenna": "rear", "verdict": "no_pair", "lat": …}` | a rear position without a fresh front partner |
| `/to_can_bus` | `0x101`, steer +4.0°, gear FORWARD, brake 0 | we command 4° left, driving forward |
| `/localization/odom` | `x 12.40, y −3.10, yaw 92°, v 2.0` | the pose of `base_link` now, with its covariance |
| `/localization/status` | level WARN, `DEGRADED bridging`, `age_s 0.62` | no accepted fix for 0.62 s, the model carries the pose |

<details>
<summary>All inputs and outputs, with types and rates</summary>

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `/gnss/raw/front`, `/gnss/raw/rear` | `sensor_msgs/NavSatFix` | every delivery | Status FIX: a new position in the published stream. NO_FIX: dropped by the feed checks, only remembered |
| in | `/gnss/hygiene` | `std_msgs/String` (JSON) | per dropped delivery | Only verdict `no_pair` is used, as an unpaired position |
| in | `/gnss/vel` | `geometry_msgs/TwistStamped` | 50 Hz | Front receiver speed, used once per new front position |
| in | `/to_can_bus` | `can_msgs/Frame` | 50 Hz | Our `0x101` command: steering, gear, brake |
| in | `/nav_telemetry` | `std_msgs/String` | controller rate | The `STATUS:` line tells whether our commands drive the wheels |
| out | `/tf` `map → base_link` | `geometry_msgs/TransformStamped` | 50 Hz | `ekf` mode only, stamped now |
| out | `/localization/odom` | `nav_msgs/Odometry` | 50 Hz | Pose and covariance of x, y and yaw, speed and yaw rate in `base_link` |
| out | `/localization/status` | `diagnostic_msgs/DiagnosticStatus` | 50 Hz | OK, WARN (DEGRADED) or ERROR (LOST), with a reason and values |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | The same summary, hardware ID `localization` |

</details>

## 3. Design

### 3.1 From messages to a pose

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_node-pipeline-dark.svg">
  <img alt="Callbacks feed the filter as messages arrive, a 50 Hz tick publishes" src="images/diagrams/localization_node-pipeline-light.svg">
</picture>

Each callback hands one measurement to the filter as soon as it arrives.

1. **Positions.** A raw position with status FIX gets a measurement time from its Octane stamp (`StampClock`, explained in [[Localization Filter]]). It is projected to `map` with the same UTM projector and map origin as [[shuttle_tf_node]] and [[waypoint_node]]. Then it goes to the filter as a front or rear antenna position. Each antenna corrects the filter on its own, and the pair together pins the heading.
2. **Repeats.** While the shuttle moves, a position that is bit for bit the same as that antenna's previous one is an old epoch under a fresh stamp, and is skipped. A FIX that repeats a position the feed checks dropped earlier is skipped too. At rest, the same position is simply the current one.
3. **Unpaired positions.** When one antenna drops out, `beacon_node` publishes nothing, but it reports the other antenna's new positions on `/gnss/hygiene` as `no_pair`. The node passes these on as unpaired. They can keep a confident filter going through a one antenna dropout. They cannot revive a filter that is already bridging, because one antenna alone could be swapped or broken.
4. **Speed.** `/gnss/vel` is republished at 50 Hz. The node uses it once, for the front position with the same stamp.
5. **Inputs.** Our steering angle, gear and brake count are the filter's inputs. They are used only while the controller says it is `NAVIGATING`, `MANUAL` or in `SAFE_STOP`, and only while both its telemetry and the commands are fresh. In IDLE, or when someone drives with the Xbox controller, the ECU ignores `0x101`, so the filter runs without steering and assumes the current turn goes on. In NEUTRAL the last driving direction is kept. A brake count at full brake becomes a deceleration, after the brake's dead time.

A 50 Hz timer publishes the pose predicted from the newest correction to now, so it never lags by the GNSS latency.

### 3.2 Status

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_node-status-dark.svg">
  <img alt="The status levels and what moves the filter between them" src="images/diagrams/localization_node-status-light.svg">
</picture>

The status counts from when the newest accepted position was measured.

- **LOST** at start, until a front and rear pair with the right distance between them arrives. LOST again after bridging longer than `bridge_s` or further than `bridge_m`. LOST latches until a new consistent pair restarts the filter.
- **DEGRADED** for `settle_s` after a start, while bridging a gap longer than `ok_age_s`, or when most recent positions fail the gate (`inconsistent`, and then none of them is applied).
- **OK** otherwise. Coming back from DEGRADED needs an age below 0.8 × `ok_age_s`, so the status doesn't flicker at the threshold.

The status message reads like `DEGRADED bridging`. Its values include the age, the distance bridged, the position and heading sigmas, whether the steering input is on, the antenna distance in use and counters for every verdict.

### 3.3 How the controller reacts

With `localization_source: filter`, [[trajectory_controller]] follows this status instead of watching `/gnss/vel`, and takes its speed from `/localization/odom`.

| Status | Controller |
|---|---|
| OK | Normal. `/start_navigation` and the switch to MANUAL need OK |
| DEGRADED | Keeps driving, with the target speed capped at `degraded_speed_cap_mps` (1.0 m/s) |
| LOST, unknown level, or no status or odom for 0.3 s | SAFE_STOP, latched until `/resume` |

In SAFE_STOP with the filter, the controller holds the steering angle it was commanding, so the shuttle brakes on the arc it was driving. The filter keeps steering on during SAFE_STOP for the same reason, and its brake input dead-reckons the stop.

> [!CAUTION]
> In LOST the node still publishes a dead-reckoned pose, so a controlled stop has something to follow. That pose must not be driven on. Anything that moves the shuttle has to watch the status, not just the transform.

### 3.4 Antenna distance at start

The lever arms of the two antennas come from `nift_common`'s `vehicle.yaml` and are not measured yet. If the distance the antennas actually report differs from the configured one, a strict filter would refuse every start pair. Instead, at the first start, the filter collects tight pairs, at rest or within one receiver epoch while driving. Once five of them agree within 6 cm, it adopts their median as the antenna distance and moves the rear lever arm to match. The front lever arm stays, because it defines `base_link` as in [[shuttle_tf_node]], so a wrong front value only shifts the pose along the heading, exactly as in direct mode. The node logs a warning once, and the status shows `antenna_baseline_source measured`. A restart never relearns the distance, because the geometry can't change during a run.

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_node-config-dark.svg">
  <img alt="Where each group of parameters acts" src="images/diagrams/localization_node-config-light.svg">
</picture>

The shuttle's values are in [`config/localization.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/localization.yaml). The geometry, the full brake count and the map origin default to `nift_common`, so they are left out of the file. The launch component [`components/localization.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/components/localization.py) sets the mode, both lever arms and the map origin. In simulation it also sets `gnss_delay_s` (0 on the ideal feed, 0.061 s on the realistic feed model) and `speed_point_x_m` (the rear axle in the kinematic sim, `base_link` in CARLA).

<details>
<summary>The main parameters, grouped by where they act</summary>

| Group | Parameter | Shuttle value | Meaning |
|---|---|---|---|
| Node | `mode` | `ekf` | `ekf` publishes the TF, `shadow` only odom and status |
| | `publish_rate_hz` | 50 | Tick rate |
| Measurement time | `gnss_delay_s` | 0.061 | Mean age of a position at its first delivery |
| Inputs | `steer_input_states` | `NAVIGATING, MANUAL, SAFE_STOP` | Controller states in which our `0x101` drives the wheels |
| | `telemetry_timeout_s` | 0.5 s | Telemetry or commands older than this turn the steering input off |
| | `brake.decel_mps2` | 0.6 | Deceleration while braking. 0 turns the brake input off |
| | `brake.dead_time_s` | 0.47 s | Command to deceleration |
| Model | `antenna.front_x_m`, `antenna.rear_x_m`, `antenna.y_m` | from `vehicle.yaml`, 0.0 | Antenna positions in `base_link` |
| | `speed_point_x_m` | front antenna | Where the GNSS speed is measured |
| | `filter.steer_tau_s` | 0.0 | Wheel lag behind the command. 0 means none |
| Correct | `filter.gate_pos` | 13.8 | Position gate, chi-square with 2 degrees of freedom at 99.9 % |
| | `filter.stale_drain` | 0.5 | How fast the backlog after a gap is assumed to drain, in s per s |
| Status | `filter.ok_age_s` | 0.5 s | No accepted position this long gives DEGRADED |
| | `filter.bridge_s`, `filter.bridge_m` | 1.5 s, 3.0 m | Bridging longer or further than this gives LOST. Keep `bridge_s` at least 0.3 s below `beacon_node`'s `hygiene.reset_s` |
| | `filter.settle_s` | 0.5 s | DEGRADED after a start |
| Start | `filter.reinit_yaw_deg` | 20° | A restart pair must agree with the dead-reckoned heading |
| | `filter.baseline_tol_m` | 0.15 m | Start pair distance tolerance |
| | `filter.baseline_learn_pairs`, `filter.baseline_learn_spread_m` | 5, 0.06 m | Pairs needed to adopt a measured antenna distance. 0 pairs refuses to start instead |

Every other field of `FilterConfig` can be set as `filter.<field>`.

</details>

## 5. Failure modes and health

The node never stops publishing on its own. Every problem shows up in the status level and its reason, and the controller acts on that.

<details>
<summary>What happens when an input is missing, stale or wrong</summary>

| Problem | What the node does | Status |
|---|---|---|
| No GNSS pair yet | Publishes status only, no pose | LOST `uninitialised`, with what it waits for |
| Antenna distance is not the configured one | Learns it from tight pairs at the first start, then starts | DEGRADED `settling`, then OK. Logged once |
| Antenna distance unstable at start | Refuses to start | LOST, with the spread it saw |
| Both antennas silent for a short time | Bridges on the model | DEGRADED `bridging` after 0.5 s |
| Silent longer than 1.5 s, or 3 m driven | Dead-reckons, must not be driven on | LOST `outage` or `distance` |
| One antenna silent | Uses the other's unpaired positions while confident | OK |
| A single jump in one position | Rejected by the gate | OK, counted as `rejected` |
| Persistent offset, e.g. RTK float | Most positions fail the gate, none are applied | DEGRADED `inconsistent`, then LOST and a restart |
| Swapped antennas at a restart | Refuses the pair, its heading is flipped | LOST with `restart refused` |
| Backlog after a gap | Re-times old positions instead of dragging the pose back | DEGRADED until fresh positions arrive |
| Messages out of order | Rewinds up to 1 s and replays | unchanged. Older ones are dropped as `late` |
| Controller telemetry stale | Turns the steering input off | `steering_input off` |

</details>

## 6. Running and testing

The launch picks the mode with the `filter` component or the `localization` argument.

```bash
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic localization:=ekf     # the filter drives
ros2 launch nift_bringup system.launch.py profile:=sim localization:=shadow           # record it beside the direct TF
ros2 topic echo /localization/status
```

The filter has no ROS dependency, so its tests drive a simulated bicycle with exact arcs and feed it 10 Hz GNSS epochs from both antennas. The node tests call its callbacks on a controlled clock and record what it publishes, with no DDS round trips. The GNSS feed checks upstream have their own tests.

<details>
<summary>What the tests cover</summary>

| File | Covers |
|---|---|
| `test_localization_filter.py` | cm tracking straight and at full lock, prediction to now, bridging and the status timeline for gaps of 0.3 to 3 s, the distance bound, one antenna dropouts, unpaired positions, jumps, RTK float scatter, persistent offsets, out of order and jittered stamps, repeats, reversing with and without the gear, swapped pairs, backlog after a gap, braking, curvature limits, learning the antenna distance, `StampClock` |
| `test_localization_node.py` | a clean drive, `shadow` publishes no TF, bad modes refused, steering only while the stack drives and while telemetry is fresh, NEUTRAL keeps the direction, repeats of dropped positions, unpaired positions, old hygiene messages, LOST while braking, status levels and messages, lever arm learning, other CAN frames ignored |
| `test_gnss_hygiene.py` | `beacon_node`'s feed checks: older epochs, stuck feeds, jumps, swaps, RTK float, clock steps and late bursts |
| `nift_control/test/test_localization_source.py` | the controller's side: start needs OK, DEGRADED caps the speed, LOST and silence stop, SAFE_STOP holds the steering |

</details>

```bash
colcon test --packages-select nift_sensor --pytest-args -k localization
```

## 7. Background

- [[Localization Filter]] explains the filter itself: the state, the bicycle model, the gate, late messages and the GNSS backlog.
- [[GNSS RTK]] covers where the positions, the speed and their latency come from.
- [[Coordinate Frames and TF2]] covers `map`, `base_link` and the UTM projection.
