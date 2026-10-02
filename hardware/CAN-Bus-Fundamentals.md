# CAN Bus Fundamentals

> One-line summary. Layer: Hardware. Code: [nift_control/dbw_interface](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/dbw_interface)

## Functionality

<!-- Why the shuttle uses CAN. Which devices sit on the bus, and what the autonomy stack sends over it. -->

## Concepts

<!-- Ideas for this section:
- Bus topology: two wires (CAN_H, CAN_L), termination resistors, every node hears every frame
- Frame anatomy: identifier (11-bit standard or 29-bit extended), DLC, up to 8 data bytes, CRC
- Arbitration: the lowest ID wins the bus
- Bitrate (the shuttle runs at 500 kbit/s)
- Byte order: Intel (little-endian) versus Motorola (big-endian) signals
- DBC files: messages, signals, start bit, length, factor and offset
-->

## Design

<!-- How the NiFT stack uses these ideas. Link to the CAN frame table in the nift_control README, and to the Drive-by-Wire Interface page for the details. -->

## References

<!-- Candidates:
- CSS Electronics, "CAN Bus Explained: A Simple Intro": https://www.csselectronics.com/pages/can-bus-simple-intro-tutorial
- CSS Electronics, "DBC File Explained": https://www.csselectronics.com/pages/can-dbc-file-database-intro
-->
