# CAN Bus

> How a CAN bus lets the computers in a vehicle talk to each other, from voltages on two wires up to DBC files. Used by: [[dbw_interface]]

## 1. Concepts

<details>
<summary><b>ECUs share one bus</b></summary>

CAN bus (Controller Area Network) is the standard network that lets the electronic control units (ECUs) in a vehicle or machine talk to each other quickly and reliably, without a central host computer ([CAN Bus Explained](https://www.csselectronics.com/pages/can-bus-simple-intro-tutorial)).

An ECU is a small computer that controls one function of the vehicle, such as steering or braking. It is built from a microcontroller (MCU), a CAN controller and a CAN transceiver. On the bus, every ECU is a node.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/can_bus-topology-dark.svg">
  <img alt="Every ECU hangs off the same pair of wires, with a resistor at each end" src="images/diagrams/can_bus-topology-light.svg">
</picture>

All nodes connect to the same pair of wires, so every frame one node sends reaches all the others. There is no address and no master. Each node keeps the frames it cares about and ignores the rest, based on the frame's ID. A 120 Ω resistor closes each end of the bus, as the next section explains. The computer reaches the bus through a USB-to-CAN adapter.

</details>

<details>
<summary><b>Bits on the wire</b></summary>

The bus is a twisted pair of wires, CAN_H and CAN_L. A bit is coded as the voltage difference between them.

| Bit | Logical value | CAN_H | CAN_L | Difference |
|---|---|---|---|---|
| Dominant | 0 | about 3.5 V | about 1.5 V | about 2 V |
| Recessive | 1 | about 2.5 V | about 2.5 V | about 0 V |

A node drives the wires apart to send a dominant bit and lets them float back together for a recessive bit. So when two nodes send at the same time, a dominant 0 overrides a recessive 1. This "wired AND" is what makes arbitration work. Because the receiver only looks at the difference, noise that hits both wires equally cancels out.

Each end of the bus has a 120 Ω termination resistor between CAN_H and CAN_L. It absorbs the signal at the end of the line, so the signal doesn't reflect back and corrupt later bits. With both resistors in place, you measure about 60 Ω between CAN_H and CAN_L on an unpowered bus. All nodes must also agree on the bitrate. Classic CAN runs at up to 1 Mbit/s, and 250 or 500 kbit/s are common in vehicles.

</details>

<details>
<summary><b>Arbitration</b></summary>

Only one node can send at a time. When two nodes start together, they settle it bit by bit while sending their IDs. Each node reads the bus back as it sends. A node that sends a recessive 1 but reads a dominant 0 knows it lost, so it stops and tries again later. The frame with the lower ID wins, because its first 0 comes earlier. So the ID is also the frame's priority, and the winning frame goes through without damage.

Here two nodes start sending at the same moment. One sends ID `0x100`, the other `0x101`.

| ID bit | 10 | 9 | 8 | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| `0x100` | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | **0** |
| `0x101` | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | **1** |
| Bus | 0 | 0 | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | **0** |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/can_bus-arbitration-dark.svg">
  <img alt="Arbitration between ID 0x100 and ID 0x101: the lower ID wins" src="images/diagrams/can_bus-arbitration-light.svg">
</picture>

The IDs are equal up to the last bit. There, node A sends a dominant 0 and node B a recessive 1. The bus shows 0. Node A sees what it sent and carries on. Node B sees a bit it didn't send, so it falls silent and becomes a receiver. It sends its frame again once the bus is free. Nothing was lost, and node A's frame was never disturbed.

</details>

<details>
<summary><b>The CAN frame</b></summary>

A classic CAN data frame with a standard 11-bit ID has these fields on the wire, in this order.

| Field | Bits | What it holds |
|---|---:|---|
| SOF | 1 | Start of frame, one dominant bit that wakes up every receiver. |
| ID | 11 | The identifier, 11 bits here (29 bits in an extended frame). It names the message and sets its priority. |
| RTR | 1 | Remote Transmission Request. 0 for a data frame that carries data, 1 for a remote frame that asks another node for data. |
| IDE | 1 | Identifier Extension. 0 for a standard ID, 1 for an extended ID. |
| r0 | 1 | Reserved. |
| DLC | 4 | Data Length Code, the number of data bytes from 0 to 8. |
| Data | 0 to 64 | The payload, up to 8 bytes. |
| CRC | 15 | A checksum that lets receivers detect a corrupted frame. |
| CRC delimiter | 1 | One recessive bit. |
| ACK | 1 | Every node that received the frame correctly drives this bit dominant, so the sender knows it arrived. |
| ACK delimiter | 1 | One recessive bit. |
| EOF | 7 | End of frame, seven recessive bits. |

Software usually only deals with the ID, the flags, the DLC and the data. The controller chip handles the rest.

With 8 data bytes the frame is 108 bits long, plus 3 bits of gap before the next frame. The controller also inserts a stuff bit after five equal bits in a row, so the receivers stay in sync. At 500 kbit/s, a full 8-byte frame takes about a quarter of a millisecond.

</details>

<details>
<summary><b>Byte order</b></summary>

A signal can be longer than one byte, such as a 16-bit steering value. Then the sender and the receiver must agree on the order of its bytes. Intel order (little-endian) puts the least significant byte first. Motorola order (big-endian) puts the most significant byte first.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/can_bus-byte-order-dark.svg">
  <img alt="The same two bytes read in Intel and in Motorola order" src="images/diagrams/can_bus-byte-order-light.svg">
</picture>

The same two bytes give very different numbers in the two orders. Intel order reads `E2 07` as `0x07E2`, which is 2018. Motorola order reads it as `0xE207`, which is 57,863. A receiver that guesses wrong gets values that are far off, or values that jump wildly as the low byte changes.

</details>

<details>
<summary><b>DBC files</b></summary>

A DBC file is a text database that describes the messages on a CAN bus. For each message it lists the ID, a name, the length and the node that sends it. For each signal inside a message it lists the start bit, the length in bits, the byte order and whether the value is signed. It also gives a factor and an offset that turn the raw number on the wire into a physical value.

$`\displaystyle \text{physical} = \text{raw} \times \text{factor} + \text{offset}`$

A signal line in a DBC file looks like this. It is a common textbook example, not one of the shuttle's signals.

```
SG_ EngineSpeed : 24|16@1+ (0.125,0) [0|8031.875] "rpm" Vector__XXX
```

| Part | Meaning |
|---|---|
| `EngineSpeed` | Signal name |
| `24\|16` | Starts at bit 24 and is 16 bits long |
| `@1` | Byte order. `1` is Intel (little-endian), `0` is Motorola (big-endian) |
| `+` | Unsigned. `-` would mean signed |
| `(0.125,0)` | Factor and offset |
| `[0\|8031.875]` | Minimum and maximum physical value |
| `"rpm"` | Unit |
| `Vector__XXX` | Receiving node, here a placeholder for "none named" |

Tools such as DBC editors and the Python library cantools read the file, so you can decode and encode frames without working out the bits by hand.

> [!TIP]
> A DBC file can disagree with itself or with the hardware, for example a signal declared in one byte order while the comment's example uses the other. Check every multi-byte signal against the real vehicle before trusting it.

</details>

## 2. In our stack

NiFT gave us the DBC file for the shuttle's drive-by-wire ECU. We opened it in an online [DBC editor](https://www.csselectronics.com/pages/dbc-editor-can-bus-database) to learn which frames the shuttle needs for each action. Two frames do all the driving. Frame `0x101` carries the gear, brake, pedal and steering commands. Frame `0x100` requests the emergency stop, and its lower ID gives it priority. The bus runs at 500 kbit/s.

The steering value is the only signal in these frames that is longer than one byte. The shuttle reads it low byte first, in Intel order, which we confirmed by driving the real shuttle. [[dbw_interface]] has the full byte layout, the scaling and the code that builds the frames. [[SocketCAN]] covers how the Linux computer puts them on the bus.

## 3. References

- CSS Electronics, "CAN Bus Explained: A Simple Intro": https://www.csselectronics.com/pages/can-bus-simple-intro-tutorial
- CSS Electronics, "DBC File Explained": https://www.csselectronics.com/pages/can-dbc-file-database-intro
- Texas Instruments, "Introduction to the Controller Area Network (CAN)", application report SLOA101: https://www.ti.com/lit/an/sloa101b/sloa101b.pdf
- cantools, a Python library for DBC files: https://github.com/cantools/cantools
