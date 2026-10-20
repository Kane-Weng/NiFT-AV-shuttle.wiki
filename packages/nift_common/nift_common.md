# nift_common

> The facts every package shares, written down once: the shuttle's size and limits, where its sensors sit, the drive-by-wire CAN protocol and the map origin. It has no nodes. Code: [`nift_common/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_common)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_common-role-dark.svg">
  <img alt="vehicle.yaml feeds the nift_common modules, which every Python package imports, while the URDF loads the YAML directly and a few non-Python copies are checked by tests" src="images/diagrams/nift_common-role-light.svg">
</picture>

<sub>Each outer box is a layer. Python packages import the modules; files that can't import Python read the YAML or keep a checked copy.</sub>

`nift_common` sits at the bottom of the workspace. It depends on no other nift package, so every other package can depend on it without creating a cycle. It holds three Python modules and one YAML file, and nothing in it runs on its own.

Most packages use it through a plain Python import. [[nift_control]] takes the wheelbase and steering limit for its controllers and the CAN constants for its drive-by-wire bridge. [[nift_sensor]] takes the antenna and LiDAR mounts and the map origin. [[nift_waypoint]] takes the turn radius and the map origin. [[nift_bringup]] takes the map origin as the default of its launch arguments. The simulator in [[nift_carla]] takes all of it, so the simulated shuttle has the same size, limits and CAN protocol as the real one.

The robot description in [[shuttle_description]] is not Python. Its xacro files load `vehicle.yaml` directly, so the URDF that feeds the TF tree is built from the same numbers.

## 2. Why one source of truth

A vehicle's geometry turns up in many places. The steering controller needs the wheelbase. The TF tree needs the antenna and LiDAR mounts. The CAN encoder needs the steering limit. The simulator needs the mass and the size. The dashboard draws the shuttle to scale. If each place keeps its own copy, the copies drift apart, and the bugs that follow are quiet ones: a pose that is off by a few centimetres, or a limit that is a hair too high.

We saw the second kind. The controller once stored full lock as `0.2618` rad, which is 15.000035°. The CAN encoder's limit is exactly 15°, so every full-lock command was over the limit and logged a warning. Now the YAML stores `max_steering_deg: 15.0`, and both the radian value and the CAN limit are computed from it.

> [!IMPORTANT]
> **Change a value in `vehicle.yaml` only.** Python reads it through `ShuttleConfig`, and the URDF loads it through xacro. The few copies that can't read it are checked by tests (see Tests below).

What does not belong here is tuning. Controller gains, filter noise, thresholds and timeouts stay with the node that uses them, in its own package's YAML. `nift_common` holds facts about the shuttle, not choices about how to drive it.

## 3. Modules

### 3.1 vehicle.yaml and vehicle.py

[`vehicle.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/vehicle.yaml) holds the shuttle's geometry, its kinematic limits and its sensor mounts. It is installed as `share/nift_common/config/vehicle.yaml`, where xacro finds it with `$(find nift_common)`.

[`vehicle.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/vehicle.py) reads that file into `ShuttleConfig`, a frozen dataclass. Every key in the YAML becomes a field, and a test checks that none is missed. Frozen means a node can't change a value by accident at run time. Three values are derived rather than stored.

| Derived value | Formula | Value |
|---|---|---|
| `base_link_x` | half the wheelbase: `base_link` sits mid-wheelbase, ahead of the rear axle | 1.041 m |
| `max_curvature` | $`\tan(\delta_{max}) / L`$ | 0.129 1/m |
| `min_turn_radius` | $`1 / \kappa_{max}`$, measured at the rear axle | 7.77 m |

The module also holds `VehicleState`, the small mutable record of position, heading and speed that the controllers and filters pass around.

```python
from nift_common.vehicle import ShuttleConfig

shuttle = ShuttleConfig()
shuttle.wheel_base, shuttle.max_steering_angle, shuttle.min_turn_radius   # 2.082, 0.2618, 7.77
```

<details>
<summary>All 24 values in vehicle.yaml</summary>

| Group | Key | Value | Meaning |
|---|---|---|---|
| Geometry | `wheel_radius` | 0.228 m | |
| | `wheel_width` | 0.213 m | |
| | `wheel_base` | 2.082 m | Front axle to rear axle |
| | `wheel_tread` | 0.73533 m | Gap between the wheels. Wheel centres are tread plus width apart |
| | `front_overhang` | 0.483 m | |
| | `rear_overhang` | 0.490 m | |
| | `height` | 1.905 m | |
| | `length` | 3.055 m | |
| | `width` | 1.588 m | |
| | `base_link_height` | 0.9525 m | `base_link` above the ground |
| Limits | `max_steering_deg` | 15.0° | Full lock of the front wheels, and the `0x101` command limit |
| | `max_speed` | 4.917 m/s | The governor, 11 mph |
| | `max_accel` | 0.8 m/s² | |
| | `max_decel` | 7.0 m/s² | |
| | `mass` | 500 kg | |
| | `cog_height` | 0.658 m | Centre of gravity above the ground |
| | `brake_full_count` | 40 | Brake count from which the deceleration stops growing. Measured the same from 40 to 255; below 40 not measured |
| Sensor mounts, in `base_link` | `gnss_front_x` | 1.041 m | Front antenna ahead of `base_link`. Not measured yet |
| | `gnss_rear_x` | −1.041 m | Rear antenna, behind |
| | `gnss_z` | 0.96 m | |
| | `lidar_x` | 1.53 m | |
| | `lidar_y` | 0.0 m | |
| | `lidar_z` | 0.96 m | |
| | `lidar_pitch_deg` | 15.0° | Tilted down |

</details>

> [!WARNING]
> **The antenna offset is a placeholder.** `gnss_front_x` is half the wheelbase, not a measurement. Driving data suggest the front antenna sits 1.2 to 1.6 m ahead of `base_link`. [[shuttle_tf_node]] explains what this offset does to the pose.

### 3.2 can_protocol.py

[`can_protocol.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/can_protocol.py) is the shuttle's drive-by-wire protocol as code: the CAN IDs, the byte layout, the steering encoding, the gear codes, and pure functions that encode and decode them. The vendor describes the protocol in a DBC file. That file is not in the repository, and this module is everything the stack needs from it. The [[CAN Bus]] and [[Drive by Wire]] pages explain the background.

| ID | DLC | Purpose | Bytes |
|---|---|---|---|
| `0x101` | 5 | Drive command | gear, brake, pedal, steering low byte, steering high byte |
| `0x100` | 1 | E-stop request | non-zero requests the E-stop |
| `0x301` | 5 | The drive-by-wire unit's acknowledgement of `0x101` | the same layout as `0x101` |

The gear is 0 (neutral), 1 (forward) or 2 (reverse). Brake and pedal run from 0 to 255. Steering is clamped to ±15° and sent in steps of 0.01°, with 1500 meaning straight ahead.

$`\displaystyle raw = \mathrm{round}(100 \delta + 1500)`$

For example, forward with the pedal at 10 and the wheels at +5.18° gives the raw steering value 2018, or `0x07E2`. The frame on the wire is `01 00 0A E2 07`, with the low byte first.

The module imports no ROS. A frame is anything with `id`, `dlc`, `data`, `is_extended`, `is_rtr` and `is_error`, which a `can_msgs/Frame` has. So the same decoder runs in the controller, in the localization node, in the simulator's virtual drive-by-wire unit and in plain unit tests. The decoders return what is on the wire. They don't clip, and they don't re-apply brake priority, which is the receiver's job. They raise `ValueError` for a wrong ID, an extended, RTR or error frame, a short frame or an unknown gear.

> [!NOTE]
> This module used to live in [[dbw_interface]] as part of `can_interface.py`. That file now re-exports everything from here, so old imports keep working, and adds only what needs ROS: building `can_msgs/Frame` messages, input checks and brake priority.

### 3.3 site.py

[`site.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/site.py) holds the map origin, the latitude and longitude that the `map` frame's (0, 0) stands for. Every conversion between GNSS and the map projects from this point, so the planner, the localization and the simulator must all use the same one. Otherwise the route and the pose are shifted against each other. The [[Coordinate Frames and TF2]] page explains the projection.

The default is 42.3005, −83.6987, near the Mcity test track in Ann Arbor. The launch arguments `map_origin_lat` and `map_origin_lon` default to it and override it for another site. The origin also fixes the UTM zone (17 here), which the web dashboard keeps as a constant.

## 4. Who imports what

<details>
<summary>Users of each module, by package</summary>

| Module | Package | Used in |
|---|---|---|
| `vehicle` | [[nift_control]] | controllers, filters, control modes, the steering helper, the longitudinal tools |
| | [[nift_sensor]] | `lidar_node`, `shuttle_tf_node`, the localization node and filter, GNSS hygiene |
| | [[nift_waypoint]] | `waypoint_node` and its visualizer |
| | [[nift_bringup]] | the localization component; `shuttle_config.py` re-exports `ShuttleConfig` for older imports |
| | [[nift_carla]] | the CARLA bridge, the kinematic simulator, the plant model, the virtual drive-by-wire unit, the tools |
| `can_protocol` | [[nift_control]] | `can_interface` (re-export), `vehicle_interface`, the longitudinal controllers, control modes, the tuning tools |
| | [[nift_sensor]] | the localization node, which decodes `0x101` to know the gear and the brake |
| | [[nift_carla]] | the virtual drive-by-wire unit, route metrics, step response and plotting tools |
| `site` | [[nift_bringup]] | launch argument defaults |
| | [[nift_sensor]] | `shuttle_tf_node`, the localization node |
| | [[nift_waypoint]] | `waypoint_node` |
| | [[nift_carla]] | the bridge, the kinematic simulator, the geo helpers and most tools |

</details>

## 5. Configuration

There is nothing to configure at run time. To change a fact about the shuttle, edit `vehicle.yaml`. With `colcon build --symlink-install`, Python sees the change at once. The URDF is built when xacro runs, so relaunch whatever loads the robot description. To drive at another site, pass `map_origin_lat:=` and `map_origin_lon:=` to the launch file rather than editing `site.py`.

A few files can't import Python: the RViz navigation panel (C++), the web dashboard (TypeScript) and the CARLA asset build scripts (Blender and Unreal). Each keeps a literal copy on a line marked `owner: nift_common/vehicle.yaml` or `owner: nift_common/site.py`. When you change a value, search for that marker and update the copies, and the consistency tests tell you if you missed one.

## 6. Tests

The tests check the YAML-to-dataclass mapping, the CAN encoding against the vendor's worked example, and that every copy outside Python still matches.

<details>
<summary>The test files</summary>

| Test | Checks |
|---|---|
| `test_vehicle.py` | Every YAML key is a field with the same value; the derived values; full lock in radians never exceeds 15°; the dataclass is frozen; the map origin |
| `test_can_protocol.py` | The DBC's worked example (+5.18° gives `E2 07`); full lock encodes exactly and larger angles clamp; encode and decode round trips stay within 0.005°; command and acknowledgement decoding; wrong ID, short frame and unknown gear are rejected; the E-stop decoder |
| `test_consistency.py` | The copies in the RViz panel, the dashboard and the CARLA build scripts match `vehicle.yaml` and `site.py`; the dashboard's UTM zone matches the origin; the xacro files load `vehicle.yaml` and hold no stray copies of its numbers; the expanded URDF puts the antennas, LiDAR and wheels where the YAML says, with `base_link` as its only root |
| `test_flake8.py`, `test_pep257.py` | Code and docstring style |
| `test_copyright.py` | License header. Skipped until the source files carry one |

</details>

The consistency tests read the other packages' sources from the repository, so a build of `nift_common` alone runs them all. The URDF is expanded from the sources too, so it no longer needs `shuttle_description` installed. A file that moved or was renamed fails its test instead of skipping, so no check can quietly stop running. Only outside the repository, where the sources are missing, do the tests skip, with a warning that says so.

```bash
colcon build --symlink-install --packages-up-to nift_common
colcon test --packages-select nift_common && colcon test-result --verbose
```
