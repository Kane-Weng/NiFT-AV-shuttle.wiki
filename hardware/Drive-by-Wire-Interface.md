# Drive-by-Wire Interface

> A finite state machine that turns the controller's output into safe gear, brake and throttle commands for the shuttle. Layer: Hardware. Code: [nift_control/dbw_interface](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/dbw_interface)

## Functionality

The drive-by-wire (DBW) interface is the bridge between the controller and the signals sent over the CAN bus. The controller only produces two numbers, a steering angle and a control effort `u` for the speed. The shuttle's ECU expects something else. It wants a gear, a brake level, a pedal level and a steering value, packed into a CAN frame. The DBW interface does this translation. It also keeps track of the shuttle's state, so it never asks the hardware for something unsafe, such as shifting into reverse while the shuttle still rolls forward.

## Concepts

<details>
<summary><b>Drive-by-wire</b></summary>

In a drive-by-wire vehicle, the driver's controls have no mechanical link to the actuators. An ECU drives the steering motor, the brake and the throttle, and it takes its commands as electronic signals. That's what lets software drive the shuttle. It also means the software must follow the rules that a human driver follows without thinking.

</details>

<details>
<summary><b>Command frames and safety frames</b></summary>

The shuttle uses two frames. The command frame carries the normal driving commands many times per second. The E-stop frame has its own ID and only one job, so a stop request never shares a frame with driving data. Its lower ID (`0x100` against `0x101`) also gives it priority on the bus (see [[CAN Bus Fundamentals]]). The E-stop is a latch too. Once it is engaged, only a power cycle of the shuttle clears it, so no software bug can release it by accident.

</details>

<details>
<summary><b>Finite state machines</b></summary>

Finite state machines (FSMs) come from digital logic design, where they describe sequential circuits. An FSM is always in exactly one of a fixed set of states. A state register holds the current state. On every clock tick, the next-state logic picks the next state from the current state and the inputs. The output logic sets the outputs. In a Moore machine the outputs depend only on the state. In a Mealy machine they also depend on the inputs.

The same model fits software that must follow rules about order, like "stop before you change direction". The rule becomes a missing edge in the state diagram, so the controller can't break it even if it asks to.

</details>

## Design

### The CAN frames

| ID | Length | Purpose | Bytes |
|---|---|---|---|
| `0x101` | 5 | Drive command | gear, brake, pedal, steering low byte, steering high byte |
| `0x100` | 1 | Emergency stop | 1 requests the E-stop, 0 means no E-stop |

- **Gear:** 0 is neutral, 1 is forward, 2 is reverse.
- **Brake and pedal:** 0 to 255.
- **Steering:** the angle in degrees times 100, plus 1500, sent low byte first. The angle range is −15° to +15°, so the value runs from 0 to 3000. For example, +5.18° becomes 2018, which goes on the wire as `E2 07`.

The encoder in [`can_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/can_interface.py) checks every input before it builds a frame. It clips values that are out of range and logs a warning. If a command asks for pedal and brake at the same time, the brake wins and the pedal drops to 0.

### What the DBC file got wrong

The vendor's DBC file contradicts itself in three places. We followed its human-written comments, then confirmed the result by driving the shuttle.

| Item | DBC signal definition | DBC comment or other table | What the shuttle uses |
|---|---|---|---|
| Steering byte order | Motorola, high byte first | Worked example sends the low byte first | Low byte first |
| Steering scaling | physical = raw × 100 + 1500, which is inverted | raw = degrees × 100 + 1500 | raw = degrees × 100 + 1500 |
| Gear values | 0 forward, 1 neutral, 2 reverse | Acknowledgement table has 0 neutral, 1 forward, 2 reverse | 0 neutral, 1 forward, 2 reverse |

The lesson is that a DBC file is written by people and can be wrong. The bytes the real vehicle accepts are the final word. The tests now pin those bytes, so a later "fix" that follows the DBC would fail.

The DBC also defines a heartbeat, a fault request and four feedback frames from the ECU. The shuttle doesn't need them to drive, and the stack doesn't use them yet.

### The vehicle bridge FSM

[`NiftVehicleBridge`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/dbw_interface/vehicle_interface.py) is the FSM. The controller calls it once per control cycle at 20 Hz, so each cycle is one clock tick.

- **Inputs:** the target speed from the planner, the measured speed, and the control effort `u` from the ADRC speed controller. `u` runs from −255 to 255 and is signed like the speed. Positive `u` pushes the shuttle forward and negative `u` pushes it backward.
- **Outputs:** the gear, the brake level and the throttle (pedal) level.

| State | Meaning |
|---|---|
| `STANDBY` | Parked in neutral, holding the brake |
| `FORWARD` | Driving forward |
| `REVERSE` | Driving backward |
| `BRAKING_TO_REVERSE` | Still in forward gear, braking to a stop before shifting into reverse |
| `BRAKING_TO_FORWARD` | Still in reverse gear, braking to a stop before shifting into forward |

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

**Next-state logic.** "Target forward" means a target speed above the zero-speed tolerance of 0.1 m/s, and "target backward" means below −0.1 m/s. "Stopped" means the measured speed is within 0.1 m/s of zero. In every case the table doesn't list, the state stays the same.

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

The gear depends only on the state, like the output of a Moore machine. The throttle and the brake also depend on the input `u`, like the outputs of a Mealy machine. In each tick, the code first runs the next-state logic and then computes the outputs from the new state. In the code, `self.state` plays the role of the state register. The `if`/`elif` chain at the top of `map_signals` is the next-state logic, and the second half is the output logic.

**Why it is safe.** The diagram has no edge between `FORWARD` and `REVERSE`. A change of direction always passes through a braking state, and the gear only changes on the way out of it, which needs the shuttle to be stopped. The braking states also hold the brake at 50 or more, even when `u` is small, so the shuttle really does come to a stop. If the planner changes its mind before the shuttle stops, the braking state simply returns to the old direction. No gear change is needed, because the gear never changed. Finally, the throttle and the brake are never both above zero, which the ECU would reject.

### Testing

[`test_can_interface.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/test/test_can_interface.py) pins the wire format. It compares frames against fixed bytes captured from the encoder, so the encoder and the decoder can't drift together unnoticed. It checks that every gear, brake and pedal value survives an encode and decode round trip, and it sweeps the full steering range on its 0.01° grid. In the CARLA simulation, a virtual ECU decodes the same frames, so every simulated drive also exercises the real encoding.

## References

- D. M. Harris and S. L. Harris, *Digital Design and Computer Architecture*, chapter 3 (sequential logic and finite state machines).
- ros2_socketcan, the bridge between ROS 2 topics and SocketCAN: https://github.com/autowarefoundation/ros2_socketcan
