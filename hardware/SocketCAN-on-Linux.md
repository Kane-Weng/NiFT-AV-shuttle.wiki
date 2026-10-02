# SocketCAN on Linux

> One-line summary. Layer: Hardware. Code: [nift_control/dbw_interface](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/dbw_interface)

## Functionality

<!-- How the Linux computer on the shuttle talks to the CAN bus, and how ROS 2 messages become real frames on the wire. -->

## Concepts

<!-- Ideas for this section:
- SocketCAN: CAN interfaces show up as network interfaces (can0), used through normal sockets
- Bringing an interface up: ip link set can0 up type can bitrate 500000
- can-utils: candump, cansend, cansniffer, cangen, and what each is good for
- Virtual CAN for testing without hardware: vcan, and vxcan pairs
- The USB-to-CAN adapter on the shuttle, if relevant
-->

## Design

<!-- How the stack connects to the bus: trajectory_controller publishes can_msgs/Frame on /to_can_bus, and ros2_socketcan's sender writes them to can0. How you test this on a virtual CAN interface. -->

## References

<!-- Candidates:
- Linux kernel docs, "SocketCAN - Controller Area Network": https://docs.kernel.org/networking/can.html
- can-utils: https://github.com/linux-can/can-utils
- ros2_socketcan: https://github.com/autowarefoundation/ros2_socketcan
-->
