# Kvaser CAN Adapter

> The USB-to-CAN adapter that connects the shuttle's computer to the drive-by-wire bus, its Linux driver, and how we bring up and check `can0`. Used by: [[dbw_interface]], [[nift_bringup]]

## 1. Concepts

<details>
<summary><b>Controller, transceiver and adapter</b></summary>

A computer needs two parts to join a [[CAN Bus]]. A **CAN controller** speaks the protocol. It frames messages, handles arbitration and counts errors, but its transmit and receive pins carry logic-level signals. A **transceiver** turns those signals into the differential pair on the bus wires, CAN-H and CAN-L, and back.

A USB-to-CAN adapter packs both parts into a box, with a USB link to the computer and a CAN connector to the bus. The computer sees it as a USB device. A kernel driver turns it into a network interface.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/kvaser_can_adapter-path-dark.svg">
  <img alt="A CAN frame goes from the bus through the Kvaser and the kernel driver to can0 and the ROS nodes" src="images/diagrams/kvaser_can_adapter-path-light.svg">
</picture>

A frame from the drive-by-wire ECU crosses the bus, the adapter's transceiver and controller, and the USB cable. In the kernel, the `kvaser_usb` driver hands it to [[SocketCAN]], which delivers it on `can0`. From there, `ros2_socketcan` publishes it as a ROS message. Frames that the stack sends take the same path backwards.

</details>

<details>
<summary><b>The Kvaser Leaf</b></summary>

Kvaser is a Swedish maker of CAN interfaces. The Leaf family is their single-channel USB adapter, with a controller, a transceiver and a 9-pin D-sub connector for the bus. It runs classic CAN up to 1 Mbit/s. Our shuttle's bus runs at 500 kbit/s.

Kvaser offers its own Linux driver package (linuxcan) with its own programming interface. We don't need it. The mainline Linux kernel has had a SocketCAN driver for Kvaser's USB adapters, `kvaser_usb`, for many years. It covers the Leaf, the Leaf Pro and the other Kvaser USB devices, and it gives us a normal `can0` that every SocketCAN tool understands.

</details>

<details>
<summary><b>Kernel modules and DKMS</b></summary>

Most Linux drivers are kernel modules, pieces of kernel code that load on demand. When a USB device is plugged in, the kernel reads its vendor and product IDs and loads the module that claims them. A module is built for one exact kernel version and won't load into another.

A distribution decides which modules to build with its kernel. Desktop Ubuntu builds `kvaser_usb`. Some vendor kernels for embedded computers leave out every USB-to-CAN driver. On such a machine the adapter shows up on USB and nothing else happens.

The fix is to build the module ourselves, out of tree, from the kernel's own source for the same version. **DKMS** (Dynamic Kernel Module Support) manages such modules. We register the source with DKMS once. It builds the module for the running kernel, and builds it again whenever a kernel update installs new headers. So the driver survives normal system updates.

The kernel log prints `module verification failed ... tainting kernel` when the module loads. That is normal for a module the kernel vendor didn't sign.

</details>

<details>
<summary><b>Interface names</b></summary>

The kernel names CAN interfaces in the order their drivers register them: `can0`, `can1`, and so on. A computer with built-in CAN controllers hands out the low numbers to them first, so a USB adapter plugged in later gets the next free number.

Our stack expects `can0`. Rather than configure a different name on every machine, we stop the built-in controllers' module from loading on the shuttle's onboard computer, with a blacklist file in `/etc/modprobe.d/`. The adapter is then the only CAN interface and always `can0`.

</details>

<details>
<summary><b>Loopback and what candump shows</b></summary>

By default, a frame that one program sends on a SocketCAN interface is also delivered to every other socket on the same computer. `ros2_socketcan` turns this loopback off for its sender. So `candump can0` on the shuttle's computer shows only what other devices on the bus send, mainly the drive-by-wire ECU. Our own command frames `0x100` and `0x101` never appear there, even when they reach the bus.

To see that the stack sends, watch the interface's transmit counter or echo the ROS topic that feeds the sender.

```bash
ip -s link show can0          # the TX packets counter climbs while the stack sends
ros2 topic echo /to_can_bus   # the frames the stack hands to the sender
```

</details>

## 2. In our stack

The adapter plugs into the shuttle's onboard computer by USB and into the shuttle's drive-by-wire bus. On that computer we build `kvaser_usb` with DKMS and turn off the built-in CAN, so the adapter always comes up as `can0`. The ROS nodes run in a container that uses the host's network, so they see `can0` directly ([[Docker and GPU]]). [[dbw_interface]] describes the frames that cross it.

### 2.1 Bringing up can0

A CAN interface must be told its bitrate before it can start, and it starts down after every boot and every plug-in. These commands work on the host and inside the container, because the container may configure network links.

```bash
ip -br link | grep can                                 # adapter plugged in: can0 is listed
sudo ip link set can0 up type can bitrate 500000       # start it at the shuttle's bitrate
ip -details -statistics link show can0                 # state, bitrate, error and frame counters
candump can0                                           # frames from the drive-by-wire ECU
```

The state line should say `ERROR-ACTIVE`, which means healthy. [[SocketCAN]] explains the error states.

### 2.2 Checks

Every launch profile that uses CAN runs a preflight first ([[nift_bringup]]). It checks that `can0` exists, is up at 500 kbit/s, is not bus-off, and hears traffic. When a check fails, the same steps find the cause by hand.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/kvaser_can_adapter-checks-dark.svg">
  <img alt="Five checks from the USB plug to frames on can0, each with what a failure points to" src="images/diagrams/kvaser_can_adapter-checks-light.svg">
</picture>

<sub>Each check runs only when the one before it passes.</sub>

<details>
<summary><b>Troubleshooting, by symptom</b></summary>

| Symptom | Check or fix |
|---|---|
| No `can0` after plugging in | `lsusb` shows the adapter? `sudo dmesg \| tail` shows driver messages? `dkms status` lists `kvaser_usb` as installed for the running kernel (`uname -r`)? Try `sudo modprobe kvaser_usb` |
| `can0` gone after a system update | The update brought a new kernel. If `dkms status` doesn't show the driver installed for it, build it again with `sudo dkms autoinstall` |
| The adapter shows up as `can1` or higher | The built-in CAN module is loaded again. Check that its blacklist file is still in `/etc/modprobe.d/`, unload the module with `sudo modprobe -r <module>`, then unplug and replug |
| `can0` goes bus-off, or error counters climb | Wrong bitrate (it must be 500000), wiring or bus termination. Bring the link down, fix the cause, bring it up again |
| `candump can0` is empty | The ECU may be off, or the link is down. The stack's own frames never show here (loopback is off) |

</details>

> [!CAUTION]
> An interface that is down still lets the CAN nodes start, and every send then fails quietly ([[SocketCAN]]). Bring `can0` up before you launch, and let the preflight run.

> [!NOTE]
> We verified the driver build, its automatic loading, and the full CAN bridge inside the container on a virtual interface. The first run with the physical adapter happens at the shuttle.

## 3. References

- Linux kernel source, `drivers/net/can/usb/kvaser_usb`: https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/tree/drivers/net/can/usb/kvaser_usb
- Kvaser Leaf product family: https://www.kvaser.com/products-services/our-products/
- DKMS: https://github.com/dell/dkms
- Linux kernel documentation, "SocketCAN": https://docs.kernel.org/networking/can.html
- can-utils: https://github.com/linux-can/can-utils
