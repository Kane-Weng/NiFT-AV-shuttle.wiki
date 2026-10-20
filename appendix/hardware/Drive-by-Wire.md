# Drive-by-Wire

> How software can drive a vehicle whose controls are electronic, and the rules it must keep that a human driver keeps without thinking. Used by: [[dbw_interface]]

## 1. Concepts

<details>
<summary><b>What drive-by-wire means</b></summary>

In a conventional car, the steering wheel turns the wheels through a shaft, and the brake pedal pushes fluid to the brakes. In a drive-by-wire (DBW) vehicle, the driver's controls have no mechanical link to the actuators. An ECU drives the steering motor, the brake, the throttle or motor controller and the gear selector. It takes its commands as electronic signals.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/drive_by_wire-compare-dark.svg">
  <img alt="A conventional car links controls to wheels and brakes, a DBW vehicle sends CAN frames to an ECU" src="images/diagrams/drive_by_wire-compare-light.svg">
</picture>

That's what lets software drive a vehicle. The computer sends the same kind of signals the driver's controls would. It also means the software must follow the rules that a human driver follows without thinking.

</details>

<details>
<summary><b>From controller output to actuator commands</b></summary>

A path-following controller usually thinks in physical terms. It wants a steering angle and a speed or an acceleration. A DBW ECU thinks in actuator terms. It wants a gear, a brake level, a throttle level and a steering value, often as small integers in a vendor-defined range.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/drive_by_wire-mapping-dark.svg">
  <img alt="A mapping layer and a frame encoder sit between the controller and the ECU" src="images/diagrams/drive_by_wire-mapping-light.svg">
</picture>

So most stacks put a thin layer between the two. It picks the gear and splits one signed effort into throttle or brake. It clips each value to the range the ECU accepts and scales it into the integers on the wire. Keeping this layer in one place means only one module has to know the vendor's wire format. Everything else in the stack stays in physical units.

</details>

<details>
<summary><b>Command frames and safety frames</b></summary>

A DBW interface often uses two kinds of messages. The command frame carries the normal driving commands many times per second. A safety frame, such as an emergency stop, has its own ID and only one job.

Keeping them apart has two benefits. A stop request never shares a frame with driving data, so a bug in the driving data can't hide or cancel it. And on a CAN bus, a lower ID wins arbitration, so the safety frame can be given priority over the command frame (see [[CAN Bus]]).

> [!IMPORTANT]
> A well-designed E-stop is a latch. Once it is engaged, only a deliberate physical action, such as a power cycle, clears it. Then no software bug can release it by accident.

</details>

<details>
<summary><b>Rules a human driver keeps without thinking</b></summary>

A driver never shifts into reverse while the car still rolls forward, never presses the throttle and the brake together, and holds the brake when parked. Software has no such instincts. These rules must be written down and enforced in code.

| Rule | Why it matters | Typical enforcement |
|---|---|---|
| Stop before changing direction | Shifting while rolling can damage the drivetrain or jerk the vehicle | A state machine with no direct edge between forward and reverse |
| Never throttle and brake at once | The actuators fight each other, and many ECUs reject the command | Brake priority, which drops the throttle to zero |
| Hold the brake when stopped | The vehicle could roll on a slope | A minimum brake level in the parked state |
| Stay inside the actuator limits | Values out of range may be rejected or misread | Clip every value before encoding |

A state machine is a natural fit for the first rule. The rule becomes a missing edge in the state diagram, so the controller can't break it even if it asks to (see [[Finite State Machines]]).

</details>

<details>
<summary><b>Watchdogs and stale commands</b></summary>

Many DBW systems expect a steady stream of commands. If the stream stops, because a computer crashed or a cable came loose, the ECU can't know whether the last command is still wanted. A common answer is a watchdog. The ECU falls back to a safe state, such as braking, when no valid command arrives within a timeout. Some protocols add a counter or a checksum to each frame, so the ECU can also detect repeated or corrupted commands.

</details>

## 2. In our stack

The NiFT shuttle is a drive-by-wire vehicle with one DBW ECU on its CAN bus. [[dbw_interface]] is our mapping layer. Its vehicle bridge is a state machine that enforces the direction rule and holds a minimum brake of 50 when parked or braking to a stop. Its encoder clips every value and applies brake priority. We use two frames, a drive command on `0x101` and an E-stop on `0x100`. The shuttle's E-stop is a latch that only a power cycle clears. [[trajectory_controller]] sends it on `/trigger_estop` and latches too, so it keeps requesting the E-stop and holding the brake until the node restarts. [[dbw_interface]] has the byte layout, the states and the tests.

## 3. References

- Autoware documentation, "Vehicle Interface", how a larger open-source stack separates its controllers from the vehicle's wire format: https://autowarefoundation.github.io/autoware-documentation/main/design/autoware-interfaces/components/vehicle-interface/
- ISO 26262, "Road vehicles, Functional safety", the standard behind most safety rules for vehicle electronics: https://www.iso.org/standard/68383.html
- [[CAN Bus]] and [[SocketCAN]] for the network the frames travel on.
