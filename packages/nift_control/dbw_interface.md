# dbw_interface

> The library that turns controller outputs into the shuttle's drive-by-wire CAN frames, behind a state machine that never lets the shuttle change direction while it rolls. Package: [[nift_control]]. Code: [nift_control/dbw_interface](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/dbw_interface)

`dbw_interface` is a Python module, not a node. [[trajectory_controller]] and [[longitudinal_test]] use its bridge and encoders. The CAN wire format itself (IDs, byte layout, steering encoding, `Gear` and the decoders) lives in [[nift_common]] as `nift_common.can_protocol`, and `dbw_interface` re-exports it, so the CARLA virtual ECU ([[carla_bridge_node]]) decodes frames with the same code without depending on `nift_control`.

## 1. Functionality

The controller produces a steering angle and a control effort `u` for the speed. The shuttle's drive-by-wire ECU wants a gear, a brake level, a pedal level and a steering value, packed into a CAN frame. `dbw_interface` does this translation in two parts.

- **The vehicle bridge** (`NiftVehicleBridge` in [`vehicle_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/vehicle_interface.py)) turns `u` into gear, brake and throttle. Its state machine never shifts into reverse while the shuttle still rolls forward.
- **The encoders** ([`can_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/can_interface.py)) check these values and pack them into `can_msgs/Frame` messages. The byte layout and the decoders come from [`can_protocol.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/can_protocol.py) in [[nift_common]], the only place in the stack that defines the shuttle's wire format.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-interfaces-dark.svg">
  <img alt="The controller calls the library and publishes frames, which the real or the virtual ECU receives" src="images/diagrams/dbw_interface-interfaces-light.svg">
</picture>

The controller calls the bridge with `u`, the target speed and the measured speed. It passes the gear, brake and throttle it gets back to the encoder, with its steering angle, and publishes the frame on `/to_can_bus`. On the real shuttle, `socket_can_sender_node` from ros2_socketcan writes the frame onto `can0`. In simulation, the virtual ECU takes the same frame and calls the decoders. The E-stop encoder and decoder work the same way, so the picture leaves them out.

<details>
<summary>All six functions, their arguments and returns</summary>

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `map_signals(u, target_speed, current_speed)` | float, m/s, m/s | 20 Hz, once per control cycle | Control effort from −255 to 255, the planner's target speed and the measured speed |
| out | return of `map_signals` | (`Gear`, int, int) | same | Gear, brake 0 to 255, throttle 0 to 255 |
| in | `signed_speed(speed)` | m/s | per speed message | A measured speed, its sign ignored |
| out | return of `signed_speed` | m/s | same | The speed signed by the way the shuttle rolls, negative in `REVERSE` and `BRAKING_TO_FORWARD`. The controller feeds it to ADRC |
| in | `create_command_frame(gear, brake, pedal, steering_angle, state_label, time_msg)` | `Gear`, int, int, degrees, str, `builtin_interfaces/Time` | 20 Hz | One drive command. `state_label` only prefixes log lines |
| out | return of `create_command_frame` | `can_msgs/Frame` | same | Frame `0x101`, DLC 5 |
| in | `create_estop_frame(enable, time_msg)` | bool, `builtin_interfaces/Time` | on demand | Request (true) or don't request (false) the E-stop |
| out | return of `create_estop_frame` | `can_msgs/Frame` | same | Frame `0x100`, DLC 1 |
| in | `decode_command_frame(frame)` | `can_msgs/Frame` | per received frame | A `0x101` frame |
| out | return of `decode_command_frame` | `CommandFrame` | same | Gear, brake, pedal and steering in degrees, as they are on the wire |
| in | `decode_estop_frame(frame)` | `can_msgs/Frame` | per received frame | A `0x100` frame |
| out | return of `decode_estop_frame` | bool | same | True when the E-stop is requested |
| topic | `/to_can_bus` (published by the caller) | `can_msgs/Frame` | 20 Hz for `0x101` | Where the frames go. ros2_socketcan's sender subscribes to it |

The package's [`__init__.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/__init__.py) exports all of these, plus the `Gear` and `VehicleMode` enums and `REVERSE_GEAR_STATES`. The two decoders and `Gear` are re-exported from `nift_common.can_protocol`.

</details>

```python
from nift_control.dbw_interface import create_command_frame, Gear, NiftVehicleBridge

frame = create_command_frame(Gear.FORWARD, 0, 10, 5.18)
print(hex(frame.id), list(frame.data))  # 0x101 [1, 0, 10, 226, 7, 0, 0, 0]
```

## 3. Design

### 3.1 One control cycle

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-cycle-dark.svg">
  <img alt="One control cycle, from the controller to the CAN bus" src="images/diagrams/dbw_interface-cycle-light.svg">
</picture>

Every 50 ms the controller runs this round trip once. The bridge first moves its state machine, then maps `u` to gear, brake and throttle for the new state. The encoder checks those values and the steering angle, and packs them into a frame. The controller publishes the frame, and ros2_socketcan carries it down to the wire.

### 3.2 The CAN frames

The shuttle takes [two frames](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/can_protocol.py) and answers the drive command with a third.

| ID | DLC | Purpose | Bytes |
|---|---|---|---|
| `0x101` | 5 | Drive command | gear, brake, pedal, steering low byte, steering high byte |
| `0x100` | 1 | Emergency stop | 1 requests the E-stop, 0 means no E-stop |
| `0x301` | 5 | Acknowledgement from the ECU | the same layout as `0x101`. [[longitudinal_test]] reads its steering bytes |

In `0x101`, the gear is 0 (neutral), 1 (forward) or 2 (reverse). Brake and pedal run from 0 to 255. Steering is in steps of 0.01°, with 1500 straight ahead.

$`\displaystyle raw = \mathrm{round}(100\,\delta + 1500), \qquad \delta \in [-15°, +15°] \;\Rightarrow\; raw \in [0, 3000]`$

> [!IMPORTANT]
> **Low byte first.** The shuttle reads the steering value in Intel order (little-endian). We confirmed this by driving the real shuttle.

<details>
<summary>Steering values on the wire, the DBC mismatch and the ROS message fields</summary>

[`compute_steering`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/can_protocol.py) clips the angle to ±15°, rounds it to the 0.01° grid and splits the value into two bytes.

| Angle | Raw value | Hex | On the wire (byte 3, byte 4) |
|---:|---:|---:|---|
| −15° | 0 | `0x0000` | `00 00` |
| −5° | 1000 | `0x03E8` | `E8 03` |
| 0° | 1500 | `0x05DC` | `DC 05` |
| +5.18° | 2018 | `0x07E2` | `E2 07` |
| +15° | 3000 | `0x0BB8` | `B8 0B` |

Read in the other order, the bytes `E2 07` for +5.18° would mean 57,863 instead of 2018.

The vendor's DBC file declares the steering signal as `31|16@0+`, which is Motorola order and would put the high byte first. The worked example in the same file's comment puts the low byte first, and so does the shuttle. The encoder follows the example. The [[CAN Bus]] page explains DBC notation and byte order.

Both encoders return a `can_msgs/Frame`, the message type that ros2_socketcan sends and receives.

| Field | Value set by the encoder |
|---|---|
| `id` | `0x101` or `0x100` |
| `is_extended`, `is_rtr`, `is_error` | all false, so a standard 11-bit data frame |
| `dlc` | 5 or 1 |
| `data` | 8 bytes. The bytes past the DLC stay 0 |
| `header.stamp` | `time_msg` when the caller passes one, otherwise left at zero |
| `header.frame_id` | empty |

</details>

The E-stop ([`create_estop_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/can_interface.py)) has its own frame, so it never shares a frame with driving data. Its lower ID wins arbitration. [[trajectory_controller]] sends it on `/trigger_estop`, with full brake, and repeats both every tick until it is restarted.

> [!IMPORTANT]
> Only a power cycle clears an engaged E-stop. Sending 0 on `0x100` doesn't release it, so no software bug can release it by accident. Restart [[trajectory_controller]] first, or it requests the E-stop again.

### 3.3 The encoder

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-encoder-dark.svg">
  <img alt="The encoder fixes bad values and applies brake priority before it packs the frame" src="images/diagrams/dbw_interface-encoder-light.svg">
</picture>

[`create_command_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/can_interface.py) checks every input before it builds the frame. An unknown gear becomes neutral, and brake, pedal or steering out of range is clipped. The steering check allows a tiny float slack (`STEER_TOL_DEG`, 1e-6°), because the controller clips to full lock in radians and 0.2618 rad in degrees is 14.999999999999998°. Without the slack, every full-lock frame would log a warning. Each fix is logged with the caller's `state_label` in front, so the log shows which controller state sent the bad value. The last check is brake priority. If a command asks for pedal and brake at once, the pedal drops to 0. The ECU would reject such a frame anyway.

### 3.4 The decoders

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-decoders-dark.svg">
  <img alt="The decoders reject any frame that is not the kind they expect" src="images/diagrams/dbw_interface-decoders-light.svg">
</picture>

[`decode_command_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/can_protocol.py) and [`decode_estop_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/can_protocol.py), in [[nift_common]], are the inverse of the encoders. They raise `ValueError` for a frame that isn't a standard data frame with the expected ID and a long enough DLC. A longer DLC is fine. They return the values as they are on the wire, without clipping or brake priority, because a foreign sender may break the encoder's rules and handling that is the receiver's job.

<details>
<summary>Decoder details</summary>

A data frame here means a standard frame that is not extended, not RTR and not an error frame. The gear check only applies to `0x101`, and to `0x301` when the caller passes `can_id=CAN_ID_ACK`. The E-stop decoder treats any non-zero byte as a request.

Steering comes back on the 0.01° grid. The encoder rounds to the nearest step, so the decoded angle is within ±0.005° of the command, and every grid angle comes back exactly. For example, ±0.004° decodes as 0° and +0.006° as +0.01°. An exact half step rounds to the even value (12.345° gives 2734).

</details>

### 3.5 The vehicle bridge FSM

[`NiftVehicleBridge`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/vehicle_interface.py) is a finite state machine (see [[Finite State Machines]]), ticked by `map_signals` once per control cycle. Its inputs are the target speed, the measured speed and `u` from the ADRC speed controller, which runs from −255 to 255 and is signed like the speed.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-fsm-dark.svg">
  <img alt="The vehicle bridge FSM: a change of direction always passes through a braking state" src="images/diagrams/dbw_interface-fsm-light.svg">
</picture>

A target in the other direction doesn't flip the gear. It moves the bridge into a braking state that keeps the old gear and brakes. Only once the shuttle is stopped does the bridge enter the new direction. "Target forward" means a target above 0.1 m/s, and "stopped" means a measured speed within 0.1 m/s of zero. In the braking states, a change of mind by the planner is checked first.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-tick-dark.svg">
  <img alt="One tick: next-state logic, the state register and output logic" src="images/diagrams/dbw_interface-tick-light.svg">
</picture>

In each tick, [`map_signals`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/vehicle_interface.py) first picks the next state and then computes the outputs from the new state, clipped to 255. `reset()` puts the bridge back in `STANDBY`. `signed_speed` gives the measured speed a minus sign in both reverse-gear states, because `BRAKING_TO_FORWARD` still rolls backwards.

| State | Gear | Throttle | Brake |
|---|---|---|---|
| `STANDBY` | neutral | 0 | abs(`u`), at least 50 |
| `FORWARD` | forward | `u` when `u` > 0 | abs(`u`) when `u` ≤ 0 |
| `BRAKING_TO_REVERSE` | forward | 0 | abs(`u`), at least 50 |
| `REVERSE` | reverse | abs(`u`) when `u` < 0 | `u` when `u` ≥ 0 |
| `BRAKING_TO_FORWARD` | reverse | 0 | abs(`u`), at least 50 |

The gear depends only on the state, as in a Moore machine. The throttle and the brake also depend on `u`, as in a Mealy machine.

> [!IMPORTANT]
> **Why it is safe.** There is no edge between `FORWARD` and `REVERSE`. The gear only changes on the way out of a braking state, which needs the shuttle to be stopped. The braking states hold the brake at 50 or more, so the shuttle really does stop. The throttle and the brake are never both above zero.

### 3.6 From the topic to the wire

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-wire-dark.svg">
  <img alt="A frame goes from the topic through the kernel and the adapter onto the bus" src="images/diagrams/dbw_interface-wire-light.svg">
</picture>

The sender node hands each frame to the kernel with `send()`, and the `kvaser_usb` driver behind `can0` passes it over USB to the adapter ([[Kvaser CAN Adapter]]). Frames from the ECU travel back up to `socket_can_receiver_node` on `/from_can_bus`. The [[SocketCAN]] page explains the kernel side.

The system launch in [[nift_bringup]] starts ros2_socketcan's `socket_can_bridge.launch.xml` with its defaults. So loopback stays off, and `candump can0` on the board computer only shows the other nodes' frames.

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/dbw_interface-config-dark.svg">
  <img alt="Where each setting acts, from the FSM to the bus" src="images/diagrams/dbw_interface-config-light.svg">
</picture>

<sub>One setting per step. The table lists them all.</sub>

Only `zero_speed_tolerance` (0.1 m/s) is a constructor argument. The controller passes it from `adrc_params.yaml`. The wire constants come from the vendor's DBC file and live in [`can_protocol.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_common/nift_common/can_protocol.py) in [[nift_common]], because changing one would break the wire format. The bridge and bus settings live outside this module.

<details>
<summary>All 13 settings</summary>

| Group | Name | Value | Where | Effect |
|---|---|---|---|---|
| FSM transitions | `zero_speed_tolerance` | 0.1 m/s | `NiftVehicleBridge(zero_speed_tolerance=0.1)` | Speeds within this band count as zero, for both the target and the "stopped" check |
| Output mapping | `CAN_CMD_MAX` | 255 | `nift_common.can_protocol` | Upper clip for throttle and brake |
| Output mapping | minimum brake | 50 | hard-coded in `map_signals` | Brake floor in `STANDBY` and both braking states |
| Encoder checks | brake and pedal range | 0 to `CAN_CMD_MAX` | `create_command_frame` | Values outside are clipped with a warning |
| Encoder checks | `STEER_MAX_DEG` | 15 | `nift_common.can_protocol` | Steering clip in degrees, taken from `max_steering_deg` in `ShuttleConfig` ([[nift_common]]) |
| Encoder checks | `STEER_TOL_DEG` | 1e-6 | `can_interface.py` | Float slack on the steering range check |
| Byte packing | `STEER_FACTOR`, `STEER_OFFSET` | 100, 1500 | `nift_common.can_protocol` | $`raw = \mathrm{round}(100\,\delta + 1500)`$ |
| Byte packing | `CAN_ID_COMMAND`, `DLC_COMMAND` | `0x101`, 5 | `nift_common.can_protocol` | Drive command frame |
| Byte packing | `CAN_ID_ESTOP`, `DLC_ESTOP` | `0x100`, 1 | `nift_common.can_protocol` | E-stop frame |
| Byte packing | `CAN_ID_ACK` | `0x301` | `nift_common.can_protocol` | The ECU's acknowledgement of `0x101` |
| ros2_socketcan bridge | `interface` | `can0` | launch argument | The SocketCAN interface the sender writes to |
| ros2_socketcan bridge | `enable_frame_loopback` | false | launch argument | Whether the stack's own frames are visible locally |
| CAN bus | bitrate | 500000 | `ip link set can0 ... bitrate` | Must match the shuttle's bus |

</details>

## 5. Failure modes and health

The module publishes no diagnostics, since it isn't a node. It logs through the rclpy logger `vehicle_command_util`.

The encoder never sends a bad command. It fixes the value and logs it. An unknown gear becomes neutral, an out-of-range value is clipped, and pedal plus brake drops the pedal. A decoder raises `ValueError` on a malformed frame. The two traps are a stale measured speed, which the bridge trusts, and a `can0` that is down, which only shows as failed sends in the log.

<details>
<summary>All 8 failure cases</summary>

| Problem | What happens |
|---|---|
| Unknown gear passed to the encoder | ERROR log, the frame goes out in neutral |
| Brake, pedal or steering out of range | WARNING log, the value is clipped |
| Pedal and brake both above zero | ERROR log, the pedal is set to 0 |
| Malformed frame passed to a decoder | `ValueError`. The caller decides what to do |
| Stale or wrong measured speed | The bridge trusts it, and may think the shuttle is stopped. The caller must keep it fresh |
| E-stop engaged | Only a power cycle of the shuttle clears it. [[trajectory_controller]] keeps requesting it until the node restarts, so restart the node first |
| `can0` missing (adapter unplugged) | The ros2_socketcan bridge fails to configure, so it shows at startup |
| `can0` down (not brought up after a reboot) | The nodes start, but every send fails with `Network is down`, logged once per second |

</details>

> [!CAUTION]
> A `can0` that is down still lets the nodes start, so the stack drives a dead link. Check `ip link show can0` before driving. See [[SocketCAN]].

## 6. Running and testing

**Unit tests**

```bash
colcon test --packages-select nift_control && colcon test-result --verbose
```

[`test_can_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/test/test_can_interface.py) pins the wire format with golden bytes, encode and decode round trips, the full steering range, brake priority and malformed frames. [[nift_common]] tests `can_protocol` on its own as well. [`test_vehicle_bridge.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/test/test_vehicle_bridge.py) tests the bridge FSM.

<details>
<summary>All seven test groups</summary>

| Test | What it checks |
|---|---|
| Golden bytes | Frames match fixed bytes, including the DBC's worked example (+5.18° gives `E2 07`) and full lock in radians, so the encoder and the decoder can't drift together unnoticed |
| Gear, brake and pedal round trip | Every gear with edge values of brake and pedal survives encode and decode |
| Steering round trip | Every angle on the 0.01° grid comes back exactly, 5000 random angles come back within 0.005°, rounding goes to the nearest step, and angles past ±15° saturate |
| Steering warnings | Full lock in radians passes without a warning, a real out-of-range angle warns and is clipped |
| Brake priority and raw decoding | Brake priority survives a round trip. The decoder reports a foreign frame unfiltered and accepts a longer DLC |
| Malformed frames | Both decoders raise `ValueError` for a wrong ID, short DLC, extended, RTR or error frame, or an unknown gear |
| Bridge FSM (`test_vehicle_bridge.py`) | No direct edge between forward and reverse, the brake floor of 50, pedal and brake never together, and the speed sign in every state, negative through `BRAKING_TO_FORWARD` |

</details>

**On the shuttle**

`can0` is brought up once per boot, before the stack starts.

```bash
sudo ip link set can0 up type can bitrate 500000
```

> [!TIP]
> Launch the bridge with `enable_frame_loopback:=true` to watch the stack's own frames locally with `candump can0`.

**Without the shuttle**, we use a `vxcan` pair, because with loopback off a plain `vcan0` stays empty.

<details>
<summary>Testing on a vxcan pair</summary>

With loopback off, the kernel never delivers the sender's frames to any other socket, so `candump vcan0` stays empty. On a `vxcan` pair, the bridge runs unchanged on `vxcan0`, and `candump` and `cansend` on `vxcan1` play the ECU.

```bash
ros2 launch ros2_socketcan socket_can_bridge.launch.xml interface:=vxcan0
candump -td vxcan1                  # the stack's frames, as the ECU would see them
cansend vxcan1 302#00               # a fake frame from the ECU, which shows up on /from_can_bus
```

We ran this check with the full stack driving in the CARLA simulation. Every frame on `/to_can_bus` reached the wire byte for byte, the command frame ran at 20 Hz, and the stack never received its own frames. On a silent bus the receiver warns about a receive timeout once per second. Set `warn_on_receive_timeout:=false` to hide it.

</details>

## 7. Background

- [[Drive by Wire]] explains what a drive-by-wire vehicle is and why command and safety frames are kept apart.
- [[CAN Bus]] covers frames, IDs, arbitration, byte order and DBC files.
- [[SocketCAN]] covers how Linux and ros2_socketcan put a frame on the bus.
- [[Finite State Machines]] covers states, transitions, and Moore and Mealy machines.
