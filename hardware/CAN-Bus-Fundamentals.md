# CAN Bus Fundamentals

> The vehicle network that carries the stack's drive-by-wire commands to the shuttle. Layer: Hardware. Code: [nift_control/dbw_interface](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/dbw_interface)

## Functionality

CAN bus (Controller Area Network) is the standard network that lets the electronic control units (ECUs) in a vehicle or machine talk to each other quickly and reliably, without a central host computer ([CAN Bus Explained](https://www.csselectronics.com/pages/can-bus-simple-intro-tutorial)). NiFT built a CAN bus into the shuttle. Our software stack sends command frames over it to drive the vehicle, with the pedal, the brake, the steering and the gear.

## Concepts

<details>
<summary><b>ECUs share one bus</b></summary>

An ECU is a small computer that controls one function of the vehicle, such as steering or braking. It is built from a microcontroller (MCU), a CAN controller and a CAN transceiver. On the bus, every ECU is a node. All nodes connect to the same pair of wires, so every frame one node sends reaches all the others. Each node keeps the frames it cares about and ignores the rest, based on the frame's ID.

</details>

<details>
<summary><b>Bits on the wire</b></summary>

The bus is a twisted pair of wires, CAN_H and CAN_L. A bit is coded as the voltage difference between them. A large difference is a logical 0, called the dominant bit. No difference is a logical 1, called the recessive bit. When two nodes drive the bus at the same time, a dominant 0 overrides a recessive 1.

Each end of the bus has a 120 Ω termination resistor between CAN_H and CAN_L. It absorbs the signal at the end of the line, so the signal doesn't reflect back and corrupt later bits. All nodes must also agree on the bitrate. The shuttle runs at 500 kbit/s.

</details>

<details>
<summary><b>Arbitration</b></summary>

Only one node can send at a time. When two nodes start together, they settle it bit by bit while sending their IDs. Each node reads the bus back as it sends. A node that sends a recessive 1 but reads a dominant 0 knows it lost, so it stops and tries again later. The frame with the lower ID wins, because its first 0 comes earlier. So the ID is also the frame's priority, and the winning frame goes through without damage.

</details>

<details>
<summary><b>The CAN frame</b></summary>

A classic CAN data frame has these main fields.

| Field | What it holds |
|---|---|
| ID | 11 bits (standard) or 29 bits (extended). It names the message and sets its priority. |
| RTR | Remote Transmission Request. 0 for a data frame that carries data, 1 for a remote frame that asks another node for data. |
| DLC | Data Length Code, the number of data bytes from 0 to 8. |
| Data | The payload, up to 8 bytes. |
| CRC | A checksum that lets receivers detect a corrupted frame. |
| ACK | Every node that received the frame correctly drives this bit dominant, so the sender knows it arrived. |

A frame also has start and end markers. Software usually only deals with the ID, the flags, the DLC and the data.

</details>

<details>
<summary><b>Byte order</b></summary>

A signal can be longer than one byte, such as a 16-bit steering value. Then the sender and the receiver must agree on the order of its bytes. Intel order (little-endian) puts the least significant byte first. Motorola order (big-endian) puts the most significant byte first. The same two bytes give very different numbers in the two orders. The bytes `E2 07` read as 2018 (0x07E2) in Intel order, but as 57,863 (0xE207) in Motorola order.

</details>

<details>
<summary><b>DBC files</b></summary>

A DBC file is a text database that describes the messages on a CAN bus. For each message it lists the ID, a name, the length and the node that sends it. For each signal inside a message it lists the start bit, the length in bits, the byte order and whether the value is signed. It also gives a factor and an offset that turn the raw number on the wire into a physical value, with physical = raw × factor + offset. Tools such as DBC editors and the Python library cantools read the file, so you can decode and encode frames without working out the bits by hand.

</details>

## Design

NiFT gave us the DBC file for the shuttle's drive-by-wire ECU. We opened it in an online [DBC editor](https://www.csselectronics.com/pages/dbc-editor-can-bus-database) to learn which frames the shuttle needs for each action. Two frames do all the driving. Frame `0x101` carries the gear, brake, pedal and steering commands. Frame `0x100` requests the emergency stop. The [CAN frame table](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/README.md#can-frames) lists their bytes, and the [[Drive-by-Wire Interface]] page explains how the stack fills them.

The DBC file turned out to contradict itself, so we checked it against the real shuttle. Its signal definition says the steering value is a Motorola signal, with the high byte first. Its own worked example sends the low byte first. The shuttle drives correctly with the low byte first, as in the example. The [[Drive-by-Wire Interface]] page lists the other contradictions we found.

In the code, `can_interface.py` is the only file that knows this wire format. It builds each frame as a `can_msgs/Frame` message. It sets the ID, marks the frame as a standard data frame (not extended, not remote), sets the DLC and fills the data bytes. The trajectory controller publishes these messages on the `/to_can_bus` ROS 2 topic, and ros2_socketcan writes them onto the bus. The [[SocketCAN on Linux]] page covers that last step.

## References

- CSS Electronics, "CAN Bus Explained: A Simple Intro": https://www.csselectronics.com/pages/can-bus-simple-intro-tutorial
- CSS Electronics, "DBC File Explained": https://www.csselectronics.com/pages/can-dbc-file-database-intro
- cantools, a Python library for DBC files: https://github.com/cantools/cantools
