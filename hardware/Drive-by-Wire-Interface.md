# Drive-by-Wire Interface

> One-line summary. Layer: Hardware. Code: [nift_control/dbw_interface](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/dbw_interface)

## Functionality

<!-- What the drive-by-wire ECU does on the shuttle, and what the autonomy stack must send it to drive: gear, brake, pedal, steering, and the E-stop. -->

## Concepts

<!-- Ideas for this section:
- Drive-by-wire: actuators controlled by an ECU instead of a driver's mechanical inputs
- Command frames versus safety frames (E-stop), and why they have separate IDs
- Safety latches: an E-stop that only a power cycle can clear
- Why the controller must never ask for pedal and brake at the same time
- Why the gear must not change while the vehicle is rolling
-->

## Design

<!-- How the NiFT stack implements it. The nift_control README has the frame table and the state diagram to build on.
- Frame layout for 0x101 and 0x100, and the steering encoding (degrees x 100 + 1500, low byte first)
- Where the vendor's DBC file disagreed with itself on byte order, and how you settled it
- Input checks in the encoder: clipping, brake priority
- The vehicle bridge state machine: speed controller output to gear, brake and throttle
- Testing: fixed expected bytes, round trips, and the virtual ECU in the CARLA simulation
-->

## References

<!-- Candidates: the ros2_socketcan and can_msgs docs, and anything you used to understand the ECU. -->
