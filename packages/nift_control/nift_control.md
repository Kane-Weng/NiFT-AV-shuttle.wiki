# nift_control

> The control layer of the stack. It turns the planned path into steering, speed and the CAN frames that drive the shuttle. Code: [nift_control](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control)

> [!NOTE]
> This package is being published in steps. So far only the drive-by-wire interface, [[dbw_interface]], is public. The controllers, the speed controller tuning and the safety filters arrive in a later port, and their pages will appear here then.

## Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_control-role-dark.svg">
  <img alt="nift_control sits between planning and sensing on one side and the vehicle on the other" src="images/diagrams/nift_control-role-light.svg">
</picture>

`nift_control` sits between planning and the vehicle. The trajectory controller takes the planned path from `waypoint_node` and the shuttle's pose, speed and obstacles from `nift_sensor`. It computes a steering angle and a speed command. It then calls `dbw_interface` to turn them into CAN frames, and publishes those frames on `/to_can_bus`. On the real shuttle, ros2_socketcan writes them onto the CAN bus. In simulation, a virtual ECU in the CARLA bridge decodes the same frames. [[System Architecture]] shows the whole stack.

Only `dbw_interface` is in the public code today. The dotted boxes mark code that arrives in a later port, the controller and the virtual ECU.

## Nodes

The package has no executable yet (`console_scripts` in `setup.py` is empty).

| Module | Kind | Page |
|---|---|---|
| `nift_control.dbw_interface` | Python library | [[dbw_interface]] turns controller output into the shuttle's CAN frames, behind a direction-change state machine |

## Launch files

None yet. `setup.py` already installs any `launch/*launch.*` and `config/*.yaml` files, so the controller's launch and config files will drop in without a build change.

## Configuration

`dbw_interface` reads no ROS parameters and no config file. Its only setting is the `zero_speed_tolerance` argument of `NiftVehicleBridge` (0.1 m/s by default), which the caller passes in. The CAN constants are fixed by the shuttle's wire format. See the configuration section of [[dbw_interface]].

The package declares an exec dependency on [[nift_bringup]], which holds `ShuttleConfig`, the single source of the vehicle's constants. The controllers will read the wheelbase and the limits from there. The steering clip of ±15° in `dbw_interface` matches `ShuttleConfig.max_steering_angle`.

## Tests

```bash
colcon test --packages-select nift_control && colcon test-result --verbose
```

| Test | What it covers |
|---|---|
| `test/test_can_interface.py` | The CAN wire format. Golden bytes, encode and decode round trips, the full steering range, brake priority, and the rejection of malformed frames. Details on [[dbw_interface]] |
| `test/test_flake8.py`, `test/test_pep257.py` | Code style and docstring style |
| `test/test_copyright.py` | Skipped, because the source files have no copyright header yet |
