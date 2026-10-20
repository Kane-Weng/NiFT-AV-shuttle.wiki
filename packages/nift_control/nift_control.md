# nift_control

> The control layer of the stack. It turns the planned path into steering, speed and the CAN frames that drive the shuttle. Code: [nift_control](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_control-role-dark.svg">
  <img alt="nift_control sits between planning and sensing on one side and the vehicle on the other" src="images/diagrams/nift_control-role-light.svg">
</picture>

`nift_control` sits between planning and the vehicle. [[trajectory_controller]] takes the planned path from `waypoint_node` and the shuttle's pose, speed and obstacles from `nift_sensor`. It computes a steering angle and a speed command, and calls [[dbw_interface]] to turn them into CAN frames, which it publishes on `/to_can_bus`. On the real shuttle, ros2_socketcan writes them onto the CAN bus. In simulation, the virtual ECU in the CARLA bridge decodes the same frames. [[System Architecture]] shows the whole stack.

[[longitudinal_test]] is a tool for test sessions on the shuttle. It uses the same `dbw_interface` and ADRC code and also publishes on `/to_can_bus`, so it never runs next to the controller.

## 2. Nodes

| Executable or module | Kind | Page |
|---|---|---|
| `trajectory_controller` | node | [[trajectory_controller]] follows the path: Pure Pursuit steering, a safety filter, ADRC speed control, five modes and input watchdogs |
| `longitudinal_test` | node, command line tool | [[longitudinal_test]] runs guarded test passes that measure the shuttle's speed and steering response. `longitudinal_test tune` opens the ADRC tuner GUI and `longitudinal_test monitor` a live view of a pass |
| `nift_control.dbw_interface` | Python library | [[dbw_interface]] turns controller output into the shuttle's CAN frames, behind a direction-change state machine |

Inside the package, the node's parts are small modules with one job each: `controllers/` (Pure Pursuit, Stanley, ADRC, PID), `filters/` (the safety filters), `modes/` (one handler per mode) and `utils/` (the test tool, tuner and monitor). [[Pure Pursuit]], [[ADRC]] and [[Safety Filters]] explain the algorithms.

## 3. Launch files

The package has no launch file of its own. The system launch in [[nift_bringup]] starts `trajectory_controller` when a profile turns on the `longitudinal` component. It loads both config files and sets `lateral_enabled` (the `lateral` component), `filter_type` (`none` when perception is off) and `localization_source` (`filter` when the localization filter provides the pose). `longitudinal_test` is started by hand with `ros2 run`.

## 4. Configuration

| File | Read by | What it holds |
|---|---|---|
| [`config/planning.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/config/planning.yaml) | `trajectory_controller` | lateral controller, lookahead, speeds, goal ramp, safety filter and the braking it plans with, watchdog timeouts, DEGRADED speed cap |
| [`config/adrc_params.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/config/adrc_params.yaml) | `trajectory_controller`, and `longitudinal_test adrc` and `tune` as their defaults | ADRC gains `b0`, `w_cl`, `k_eso` and the bridge's `zero_speed_tolerance` |
| [`config/garage_pad.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/config/garage_pad.yaml) | `longitudinal_test monitor` | the test pad drawn in the monitor window. The public copy is an example pad at the map origin |

The shared vehicle facts come from [[nift_common]]: the wheelbase, size, full steering lock and top speed (`ShuttleConfig`), and the CAN wire format (`nift_common.can_protocol`), which `dbw_interface` re-exports.

## 5. Tests

```bash
colcon test --packages-select nift_control && colcon test-result --verbose
```

| Test | What it covers |
|---|---|
| `test/test_can_interface.py` | The CAN wire format: golden bytes, round trips, steering rounding and limits, brake priority and malformed frames. Details on [[dbw_interface]] |
| `test/test_localization_source.py` | The `trajectory_controller` node without DDS: GNSS and localization watchdogs, the DEGRADED speed cap, refused starts, SAFE_STOP steering, diagnostics. Details on [[trajectory_controller]] |
| `test/test_trajectory_controller.py` | The node again: `/safe_stop` in every mode, the E-stop frame and its latch, the speed sign while braking to forward, no SAFE_STOP from a stale obstacle reading, MANUAL's check behind while reversing, `lateral_controller` and the braking parameters |
| `test/test_safety_filters.py` | The filters plan with the measured braking: stopping distance, the speed caps, a simulated approach at 1 to 2 m/s, no stale close reading, the rear check |
| `test/test_vehicle_bridge.py` | The bridge FSM: no direct edge between forward and reverse, the brake floor, pedal and brake never together, the speed sign in every state |
| `test/test_steer_util.py` | The steering helpers of `longitudinal_test`: sequence parsing, the predicted turn while stopping, how the `0x301` acknowledgement follows a command |
| `test/test_longitudinal_ack.py` | `longitudinal_test` decodes the `0x301` acknowledgement with the shared steering decoder and ignores other frames |
| `test/test_flake8.py`, `test/test_pep257.py` | Code and docstring style |
| `test/test_copyright.py` | Skipped, because the source files have no copyright header |
