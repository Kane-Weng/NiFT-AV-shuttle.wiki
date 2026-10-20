# dbw_interface

> The library that turns controller outputs into the shuttle's drive-by-wire CAN frames, behind a state machine that never lets the shuttle change direction while it rolls. Package: [[nift_control]]. Code: [nift_control/dbw_interface](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/dbw_interface)

`dbw_interface` is a Python module, not an executable. It starts no node and owns no topic. Other code imports it.

- **The trajectory controller** (arrives in a later port) runs the vehicle bridge and the encoders once per control cycle, then publishes the frames on `/to_can_bus`.
- **The CARLA virtual ECU** (arrives in a later port) runs the decoders, so the simulated shuttle reads the same frames as the real one.

## Functionality

The controller produces two numbers per cycle, a steering angle and a control effort `u` for the speed. The shuttle's drive-by-wire ECU expects something else. It wants a gear, a brake level, a pedal level and a steering value, packed into a CAN frame with a fixed byte layout. `dbw_interface` does this translation.

It has two parts.

- **The vehicle bridge** (`NiftVehicleBridge` in [`vehicle_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/vehicle_interface.py)) turns `u` into gear, brake and throttle. A state machine inside it makes sure the shuttle never asks for something unsafe, such as shifting into reverse while it still rolls forward.
- **The frame encoders and decoders** ([`can_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/can_interface.py)) pack gear, brake, pedal and steering into `can_msgs/Frame` messages, and unpack them again.

`can_interface.py` is the only code in the stack that knows the shuttle's CAN wire format. Everything else passes plain values and gets back frames that are ready to send.

## Interfaces

```mermaid
flowchart LR
    ctrl["trajectory_controller<br/>(later port)"]
    subgraph dbw["dbw_interface"]
        bridge["NiftVehicleBridge<br/>map_signals()"]
        enc["create_command_frame()<br/>create_estop_frame()"]
        dec["decode_command_frame()<br/>decode_estop_frame()"]
    end
    sender["socket_can_sender_node"]
    ecu["CARLA virtual ECU<br/>(later port)"]
    real["can0 → DBW ECU"]

    ctrl -->|"u, target speed, measured speed"| bridge
    bridge -->|"gear, brake, throttle"| ctrl
    ctrl -->|"gear, brake, pedal, steering in degrees"| enc
    enc -->|"can_msgs/Frame"| ctrl
    ctrl -->|"/to_can_bus"| sender
    sender --> real
    ctrl -->|"/to_can_bus (simulation)"| ecu
    ecu -->|"can_msgs/Frame"| dec
    dec -->|"CommandFrame, bool"| ecu
```

The controller calls the bridge and then the encoder. It publishes the frame on `/to_can_bus`. On the real shuttle, `socket_can_sender_node` from ros2_socketcan writes the frame onto `can0`. In simulation, the virtual ECU takes the same frame and calls the decoders.

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `map_signals(u, target_speed, current_speed)` | float, m/s, m/s | 20 Hz, once per control cycle | Control effort from −255 to 255, the planner's target speed and the measured speed |
| out | return of `map_signals` | (`Gear`, int, int) | same | Gear, brake 0 to 255, throttle 0 to 255 |
| in | `create_command_frame(gear, brake, pedal, steering_angle, state_label, time_msg)` | `Gear`, int, int, degrees, str, `builtin_interfaces/Time` | 20 Hz | One drive command. `state_label` only prefixes log lines |
| out | return of `create_command_frame` | `can_msgs/Frame` | same | Frame `0x101`, DLC 5 |
| in | `create_estop_frame(enable, time_msg)` | bool, `builtin_interfaces/Time` | on demand | Request (true) or don't request (false) the E-stop |
| out | return of `create_estop_frame` | `can_msgs/Frame` | same | Frame `0x100`, DLC 1 |
| in | `decode_command_frame(frame)` | `can_msgs/Frame` | per received frame | A `0x101` frame |
| out | return of `decode_command_frame` | `CommandFrame` | same | Gear, brake, pedal and steering in degrees, as they are on the wire |
| in | `decode_estop_frame(frame)` | `can_msgs/Frame` | per received frame | A `0x100` frame |
| out | return of `decode_estop_frame` | bool | same | True when the E-stop is requested |
| topic | `/to_can_bus` (published by the caller) | `can_msgs/Frame` | 20 Hz for `0x101` | Where the frames go. ros2_socketcan's sender subscribes to it |

The package's [`__init__.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/__init__.py) exports all of these, plus the `Gear` and `VehicleMode` enums.

```python
from nift_control.dbw_interface import create_command_frame, Gear, NiftVehicleBridge

frame = create_command_frame(Gear.FORWARD, 0, 10, 5.18)
print(hex(frame.id), list(frame.data))  # 0x101 [1, 0, 10, 226, 7, 0, 0, 0]
```

## Design

### One control cycle

```mermaid
sequenceDiagram
    participant C as trajectory_controller
    participant B as NiftVehicleBridge
    participant E as can_interface
    participant S as socket_can_sender_node
    participant K as Kernel (can0)
    participant D as DBW ECU
    C->>B: map_signals(u, target_speed, current_speed)
    B->>B: next state, then outputs
    B-->>C: gear, brake, throttle
    C->>E: create_command_frame(gear, brake, throttle, steering)
    E->>E: validate, brake priority, pack bytes
    E-->>C: can_msgs/Frame 0x101
    C->>S: publish on /to_can_bus
    S->>K: send()
    K->>D: frame on the CAN bus
```

Every 50 ms the controller runs this round trip once. The bridge first moves its state machine, then maps `u` to gear, brake and throttle for the new state. The controller passes those three values and its steering angle to the encoder. The encoder checks them, packs them into a frame and returns it. The controller publishes the frame, and ros2_socketcan carries it down to the wire. The [[SocketCAN]] page explains the kernel side of that last step.

### The CAN frames

The shuttle needs two frames. The constants sit at the top of [`can_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/can_interface.py#L78-L92).

| ID | DLC | Purpose | Bytes |
|---|---|---|---|
| `0x101` | 5 | Drive command | gear, brake, pedal, steering low byte, steering high byte |
| `0x100` | 1 | Emergency stop | 1 requests the E-stop, 0 means no E-stop |

**The drive command `0x101`**

```mermaid
packet-beta
0-7: "gear"
8-15: "brake"
16-23: "pedal"
24-31: "steering low byte"
32-39: "steering high byte"
```

| Byte | Field | Range | Meaning |
|---|---|---|---|
| 0 | gear | 0, 1, 2 | 0 is neutral, 1 is forward, 2 is reverse |
| 1 | brake | 0 to 255 | Brake level |
| 2 | pedal | 0 to 255 | Throttle level |
| 3 | steering low byte | | Low 8 bits of the steering value |
| 4 | steering high byte | | High 8 bits of the steering value |

The steering value is the angle in degrees times 100, plus 1500.

$$
raw = \lfloor 100\,\delta + 1500 \rfloor, \qquad \delta \in [-15°, +15°] \;\Rightarrow\; raw \in [0, 3000]
$$

So one step of the raw value is 0.01°, and 1500 is straight ahead. [`compute_steering`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/can_interface.py#L98-L104) clips the angle to ±15° and splits the value into two bytes.

| Angle | Raw value | Hex | On the wire (byte 3, byte 4) |
|---:|---:|---:|---|
| −15° | 0 | `0x0000` | `00 00` |
| −5° | 1000 | `0x03E8` | `E8 03` |
| 0° | 1500 | `0x05DC` | `DC 05` |
| +5.18° | 2018 | `0x07E2` | `E2 07` |
| +15° | 3000 | `0x0BB8` | `B8 0B` |

> [!IMPORTANT]
> **Low byte first.** The shuttle reads the steering value in Intel order (little-endian). We confirmed this by driving the real shuttle. Read in the other order, the bytes `E2 07` for +5.18° would mean 57,863 instead of 2018.

> [!NOTE]
> The vendor's DBC file declares the steering signal as `31|16@0+`, which is Motorola order and would put the high byte first. The worked example in the same file's comment puts the low byte first, and so does the shuttle. The encoder follows the example. The [[CAN Bus]] page explains DBC notation and byte order.

**The E-stop `0x100`**

```mermaid
packet-beta
0-7: "enable (1 = E-stop, 0 = no E-stop)"
```

[`create_estop_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/can_interface.py#L107-L124) writes one byte. The E-stop has its own frame, so a stop request never shares a frame with driving data. Its ID is one lower than the drive command, so it wins arbitration when both are sent at once.

> [!IMPORTANT]
> An engaged E-stop on the shuttle can only be cleared by cycling its power. Sending 0 on `0x100` doesn't release it. So no software bug can release it by accident.

**The ROS message**

Both encoders return a `can_msgs/Frame`, the message type that ros2_socketcan sends and receives.

| Field | Value set by the encoder |
|---|---|
| `id` | `0x101` or `0x100` |
| `is_extended`, `is_rtr`, `is_error` | all false, so a standard 11-bit data frame |
| `dlc` | 5 or 1 |
| `data` | 8 bytes. The bytes past the DLC stay 0 |
| `header.stamp` | `time_msg` when the caller passes one, otherwise left at zero |
| `header.frame_id` | empty |

### The encoder

```mermaid
flowchart TD
    in["gear, brake, pedal, steering"] --> g{"gear is 0, 1 or 2?"}
    g -->|no| gn["ERROR log, gear = NEUTRAL"] --> b
    g -->|yes| b{"brake and pedal<br/>in 0 to 255?"}
    b -->|no| bc["WARNING log, clip"] --> s
    b -->|yes| s{"steering in ±15°?"}
    s -->|no| sc["WARNING log, clip"] --> p
    s -->|yes| p{"pedal > 0 and brake > 0?"}
    p -->|yes| pz["ERROR log, pedal = 0"] --> pack
    p -->|no| pack["pack bytes into frame 0x101"]
```

[`create_command_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/can_interface.py#L127-L174) checks every input before it builds the frame. An unknown gear becomes neutral. Values out of range are clipped. Each fix is logged with the caller's `state_label` in front, so the log shows which controller state sent the bad value. The last check is brake priority. If a command asks for pedal and brake at the same time, the brake wins and the pedal drops to 0. The ECU would reject such a frame anyway, so the encoder never sends one.

### The decoders

```mermaid
flowchart TD
    f["can_msgs/Frame"] --> t{"standard data frame?<br/>(not extended, RTR or error)"}
    t -->|no| err["raise ValueError"]
    t -->|yes| id{"expected ID?"}
    id -->|no| err
    id -->|yes| dlc{"DLC long enough?"}
    dlc -->|no| err
    dlc -->|yes| gear{"gear byte 0, 1 or 2?<br/>(0x101 only)"}
    gear -->|no| err
    gear -->|yes| out["CommandFrame or bool"]
```

[`decode_command_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/can_interface.py#L187-L216) and [`decode_estop_frame`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/can_interface.py#L219-L228) are the inverse of the encoders. They first check that the frame is the kind they expect, and raise `ValueError` if it isn't. A longer DLC is fine. They return the values as they are on the wire. They don't clip and don't apply brake priority again, because a foreign sender may break the encoder's rules, and handling that is the receiver's job. The E-stop decoder treats any non-zero byte as a request.

Steering comes back on the 0.01° grid. The encoder rounds the raw value down, so the decoded angle is never above the commanded one and at most 0.01° below it. For example, +0.004° decodes as 0° and −0.004° decodes as −0.01°.

### The vehicle bridge FSM

[`NiftVehicleBridge`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/vehicle_interface.py#L61-L154) is a finite state machine (see [[Finite State Machines]]). The controller calls `map_signals` once per control cycle at 20 Hz, so each cycle is one clock tick.

- **Inputs:** the target speed from the planner, the measured speed, and the control effort `u` from the ADRC speed controller. `u` runs from −255 to 255 and is signed like the speed. Positive `u` pushes the shuttle forward and negative `u` pushes it backward.
- **Outputs:** the gear, the brake level and the throttle (pedal) level.

```mermaid
stateDiagram-v2
    [*] --> STANDBY
    STANDBY --> FORWARD: target forward
    STANDBY --> REVERSE: target backward
    FORWARD --> BRAKING_TO_REVERSE: target backward
    FORWARD --> STANDBY: target zero and stopped
    BRAKING_TO_REVERSE --> REVERSE: stopped
    BRAKING_TO_REVERSE --> FORWARD: target forward again
    BRAKING_TO_REVERSE --> STANDBY: target zero and stopped
    REVERSE --> BRAKING_TO_FORWARD: target forward
    REVERSE --> STANDBY: target zero and stopped
    BRAKING_TO_FORWARD --> FORWARD: stopped
    BRAKING_TO_FORWARD --> REVERSE: target backward again
    BRAKING_TO_FORWARD --> STANDBY: target zero and stopped
```

The shuttle starts in `STANDBY`. A target speed in either direction sends it to `FORWARD` or `REVERSE`. From there, a target in the other direction doesn't flip the gear. It moves the bridge into a braking state that keeps the old gear and brakes. Only once the shuttle is stopped does the bridge enter the new direction. A target of zero returns to `STANDBY` once the shuttle is stopped.

| State | Meaning |
|---|---|
| `STANDBY` | Parked in neutral, holding the brake |
| `FORWARD` | Driving forward |
| `REVERSE` | Driving backward |
| `BRAKING_TO_REVERSE` | Still in forward gear, braking to a stop before shifting into reverse |
| `BRAKING_TO_FORWARD` | Still in reverse gear, braking to a stop before shifting into forward |

**One tick**

```mermaid
flowchart LR
    in["u, target_speed,<br/>current_speed"] --> ns["next-state logic<br/>(if/elif chain)"]
    reg[("self.state")] --> ns
    ns --> reg
    ns --> ol["output logic"]
    in --> ol
    ol --> out["gear, brake, throttle"]
```

In each tick, [the code](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/nift_control/dbw_interface/vehicle_interface.py#L68-L151) first runs the next-state logic and then computes the outputs from the new state. `self.state` plays the role of the state register. The `if`/`elif` chain at the top of `map_signals` is the next-state logic, and the second half is the output logic. `reset()` puts the bridge back in `STANDBY`.

**Next-state logic.** "Target forward" means a target speed above the zero-speed tolerance of 0.1 m/s, and "target backward" means below −0.1 m/s. "Stopped" means the measured speed is within 0.1 m/s of zero. In every case the table doesn't list, the state stays the same. In the braking states, a change of mind by the planner is checked first.

| Current state | Condition | Next state |
|---|---|---|
| `STANDBY` | target forward | `FORWARD` |
| `STANDBY` | target backward | `REVERSE` |
| `FORWARD` | target backward | `BRAKING_TO_REVERSE` |
| `FORWARD` | target zero and stopped | `STANDBY` |
| `BRAKING_TO_REVERSE` | target forward | `FORWARD` |
| `BRAKING_TO_REVERSE` | stopped and target zero | `STANDBY` |
| `BRAKING_TO_REVERSE` | stopped and target backward | `REVERSE` |
| `REVERSE` | target forward | `BRAKING_TO_FORWARD` |
| `REVERSE` | target zero and stopped | `STANDBY` |
| `BRAKING_TO_FORWARD` | target backward | `REVERSE` |
| `BRAKING_TO_FORWARD` | stopped and target zero | `STANDBY` |
| `BRAKING_TO_FORWARD` | stopped and target forward | `FORWARD` |

**Output logic.** All levels are clipped to 255.

| State | Gear | Throttle | Brake |
|---|---|---|---|
| `STANDBY` | neutral | 0 | abs(`u`), at least 50 |
| `FORWARD` | forward | `u` when `u` > 0 | abs(`u`) when `u` ≤ 0 |
| `BRAKING_TO_REVERSE` | forward | 0 | abs(`u`), at least 50 |
| `REVERSE` | reverse | abs(`u`) when `u` < 0 | `u` when `u` ≥ 0 |
| `BRAKING_TO_FORWARD` | reverse | 0 | abs(`u`), at least 50 |

The gear depends only on the state, as in a Moore machine. The throttle and the brake also depend on the input `u`, as in a Mealy machine.

> [!IMPORTANT]
> **Why it is safe.** The diagram has no edge between `FORWARD` and `REVERSE`. A change of direction always passes through a braking state, and the gear only changes on the way out of it, which needs the shuttle to be stopped. The braking states also hold the brake at 50 or more, even when `u` is small, so the shuttle really does come to a stop. If the planner changes its mind before the shuttle stops, the braking state simply returns to the old direction. No gear change is needed, because the gear never changed. Finally, the throttle and the brake are never both above zero, which the ECU would reject.

### From the topic to the wire

```mermaid
flowchart TB
    subgraph user["User space"]
        ctrl["trajectory_controller"] -->|"/to_can_bus (can_msgs/Frame)"| sender["socket_can_sender_node"]
        recv["socket_can_receiver_node"] -->|"/from_can_bus"| sub["subscribers"]
    end
    subgraph kernel["Kernel"]
        raw["CAN_RAW socket"] --> core["SocketCAN core"]
        core --> drv["kvaser_usb driver, interface can0"]
        drv --> core
        core --> raw2["CAN_RAW socket"]
    end
    subgraph hw["Hardware"]
        adapter["Kvaser USB-to-CAN adapter"] <--> bus["CAN bus, 500 kbit/s"] <--> ecu["Drive-by-wire ECU"]
    end
    sender -->|"send()"| raw
    raw2 -->|"read()"| recv
    drv <-->|USB| adapter
```

The controller publishes a `can_msgs/Frame` message. The sender node copies it into a `struct can_frame` and hands it to the kernel with `send()`. The kernel's CAN core passes it to the Kvaser driver, which sends it over USB to the adapter, and the adapter puts it on the bus. Frames from the ECU travel the same way back up to the receiver node, which publishes them on `/from_can_bus`.

The system launch file (in [[nift_bringup]], arrives in a later port) includes ros2_socketcan's `socket_can_bridge.launch.xml` with its defaults. So the sender writes to `can0` and keeps loopback off. No other program on the board computer sees the stack's own frames, and `candump can0` on that computer only shows frames from the other nodes on the bus.

## Configuration

```mermaid
flowchart LR
    u["u, target speed,<br/>measured speed"] --> tr["FSM transitions<br/>zero_speed_tolerance"]
    tr --> om["output mapping<br/>CAN_CMD_LIMIT, min brake 50"]
    om --> enc["encoder checks<br/>brake and pedal 0 to 255,<br/>STEER_MAX_DEG"]
    enc --> pk["byte packing<br/>STEER_FACTOR, STEER_OFFSET,<br/>CAN IDs, DLCs"]
    pk --> br["ros2_socketcan bridge<br/>interface, loopback"]
    br --> bus["can0<br/>bitrate"]
```

Only one value is a constructor argument. Everything in the encoder comes from the vendor's DBC file and is a module constant, because changing it would break the wire format. The bridge and bus settings live outside this module.

| Group | Name | Value | Where | Effect |
|---|---|---|---|---|
| FSM transitions | `zero_speed_tolerance` | 0.1 m/s | `NiftVehicleBridge(zero_speed_tolerance=0.1)` | Speeds within this band count as zero, for both the target and the "stopped" check |
| Output mapping | `CAN_CMD_LIMIT` | 255 | `vehicle_interface.py` | Upper clip for throttle and brake |
| Output mapping | minimum brake | 50 | hard-coded in `map_signals` | Brake floor in `STANDBY` and both braking states |
| Encoder checks | brake and pedal range | 0 to 255 | `create_command_frame` | Values outside are clipped with a warning |
| Encoder checks | `STEER_MAX_DEG` | 15 | `can_interface.py` | Steering clip in degrees. Matches `max_steering_angle` (0.2618 rad) in [[nift_bringup]] |
| Byte packing | `STEER_FACTOR`, `STEER_OFFSET` | 100, 1500 | `can_interface.py` | $raw = 100\,\delta + 1500$ |
| Byte packing | `CAN_ID_COMMAND`, `DLC_COMMAND` | `0x101`, 5 | `can_interface.py` | Drive command frame |
| Byte packing | `CAN_ID_ESTOP`, `DLC_ESTOP` | `0x100`, 1 | `can_interface.py` | E-stop frame |
| ros2_socketcan bridge | `interface` | `can0` | launch argument | The SocketCAN interface the sender writes to |
| ros2_socketcan bridge | `enable_frame_loopback` | false | launch argument | Whether the stack's own frames are visible locally |
| CAN bus | bitrate | 500000 | `ip link set can0 ... bitrate` | Must match the shuttle's bus |

## Failure modes and health

The module publishes no diagnostics, since it isn't a node. It logs through the rclpy logger `vehicle_command_util`.

| Problem | What happens |
|---|---|
| Unknown gear passed to the encoder | ERROR log, the frame goes out in neutral |
| Brake, pedal or steering out of range | WARNING log, the value is clipped |
| Pedal and brake both above zero | ERROR log, the pedal is set to 0 |
| Malformed frame passed to a decoder (wrong ID, extended, RTR, error, short DLC, unknown gear byte) | `ValueError`. The caller decides what to do |
| Stale or wrong measured speed | The bridge has no timeout of its own and trusts the speed it is given. A wrong speed can make it think the shuttle is stopped. The caller must keep the speed fresh |
| E-stop engaged | Only a power cycle of the shuttle clears it. Sending 0 on `0x100` does nothing |

Downstream of this module, the CAN link itself can fail. The two cases behave differently in ros2_socketcan (see [[SocketCAN]]).

- **`can0` is missing,** for example because the adapter is unplugged. The bridge fails to configure, so the problem is obvious at startup.
- **`can0` exists but is down,** for example because `ip link set can0 up` was forgotten after a reboot. The nodes start normally. Every send then fails with `Network is down`, which is only logged once per second.

> [!CAUTION]
> An interface that is down still lets the nodes start, so the stack drives a dead link. Check `ip link show can0` (or `/sys/class/net/can0/operstate`) before driving.

## Running and testing

**Unit tests**

```bash
colcon test --packages-select nift_control && colcon test-result --verbose
```

[`test_can_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/test/test_can_interface.py) pins the wire format.

| Test | What it checks |
|---|---|
| [Golden bytes](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/test/test_can_interface.py#L29-L48) | Frames match fixed bytes captured from the encoder before the decoders existed, so the encoder and the decoder can't drift together unnoticed |
| [Gear, brake and pedal round trip](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/test/test_can_interface.py#L51-L59) | Every gear with edge values of brake and pedal survives encode and decode |
| [Steering round trip](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/test/test_can_interface.py#L62-L90) | A sweep of the full range on the 0.01° grid and 5000 random angles. The decoded angle is never above the command and at most 0.01° below. Angles past ±15° saturate |
| [Brake priority and raw decoding](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/test/test_can_interface.py#L93-L108) | Brake priority survives a round trip. The decoder reports a foreign frame unfiltered and accepts a longer DLC |
| [Malformed frames](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_control/test/test_can_interface.py#L111-L137) | Both decoders raise `ValueError` for a wrong ID, short DLC, extended, RTR or error frame, or an unknown gear |

The bridge FSM has no unit test yet.

**On the shuttle**

`can0` is brought up once per boot, before the stack starts.

```bash
sudo ip link set can0 up type can bitrate 500000
```

> [!TIP]
> Launch the bridge with `enable_frame_loopback:=true` to watch the stack's own frames locally with `candump can0`.

**Without the shuttle**

A plain `vcan0` doesn't work with the default launch. With loopback off, the kernel never delivers the sender's frames to any other socket, so `candump vcan0` stays empty. A `vxcan` pair avoids this. The bridge runs unchanged on `vxcan0`, and `candump` and `cansend` on `vxcan1` play the drive-by-wire ECU.

```bash
ros2 launch ros2_socketcan socket_can_bridge.launch.xml interface:=vxcan0
candump -td vxcan1                  # the stack's frames, as the ECU would see them
cansend vxcan1 302#00               # a fake frame from the ECU, which shows up on /from_can_bus
```

We ran this check with the full stack driving in the CARLA simulation. Every frame on `/to_can_bus` reached the wire byte for byte, the command frame ran at 20 Hz, and the stack never received its own frames. In simulation, the virtual ECU also decodes every frame, so every simulated drive exercises the real encoding.

> [!NOTE]
> On a bus with no traffic, the receiver warns about a receive timeout once per second. That is expected on a silent virtual bus. Set `warn_on_receive_timeout:=false` to hide it.

## Background

- [[Drive by Wire]] explains what a drive-by-wire vehicle is and why command and safety frames are kept apart.
- [[CAN Bus]] covers frames, IDs, arbitration, byte order and DBC files.
- [[SocketCAN]] covers how Linux and ros2_socketcan put a frame on the bus.
- [[Finite State Machines]] covers states, transitions, and Moore and Mealy machines.
