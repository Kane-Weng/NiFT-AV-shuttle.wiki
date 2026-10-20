# SocketCAN

> How a Linux computer reaches a CAN bus through the kernel's SocketCAN subsystem, and how ros2_socketcan bridges it to ROS 2 topics. Used by: [[dbw_interface]]

## Concepts

<details>
<summary><b>User space and kernel space</b></summary>

Linux splits a computer into two worlds. The kernel runs in kernel space. It owns the hardware, the device drivers and the network stack. Normal programs, including every ROS 2 node, run in user space. A user-space program can't touch hardware directly. It asks the kernel for help through system calls such as `socket()`, `read()` and `write()`. This split stops a crashing program from taking down the whole machine, and it lets one driver serve many programs at once.

</details>

<details>
<summary><b>File descriptors</b></summary>

When a program opens a file, a pipe or a network connection, the kernel gives it back a small integer called a file descriptor. The program passes that number to every later system call. The same `read()`, `write()` and `close()` calls work on all of these, which is what people mean by "everything is a file" in Linux. A program can also wait on a descriptor with `select()` (or its newer relatives `poll()` and `epoll()`). The call returns as soon as the descriptor is ready to read or write, or when a timeout runs out.

</details>

<details>
<summary><b>Sockets</b></summary>

A socket is the kernel's endpoint for network communication. A program creates one with `socket(domain, type, protocol)`.

- **Domain:** the kind of network, also called the address or protocol family. `AF_INET` is IPv4, and `AF_CAN` (or `PF_CAN`, the same value) is CAN.
- **Type:** the style of communication. `SOCK_STREAM` is a reliable byte stream like TCP. `SOCK_DGRAM` sends separate messages like UDP. `SOCK_RAW` gives direct access to raw frames.
- **Protocol:** the exact protocol inside that family.

```mermaid
sequenceDiagram
    participant P as Program
    participant K as Kernel
    P->>K: socket(PF_CAN, SOCK_RAW, CAN_RAW)
    K-->>P: file descriptor
    P->>K: ioctl(SIOCGIFINDEX, "can0")
    K-->>P: interface index
    P->>K: bind(fd, index)
    P->>K: setsockopt(filters, loopback, ...)
    loop while running
        P->>K: send() or read()
    end
    P->>K: close(fd)
```

After creating the socket, the program calls `bind()` to attach it to an address. For an internet socket the address is an IP address and a port. For a CAN socket it's a network interface. The program then tunes the socket with `setsockopt()` and moves data with `send()` and `read()`.

</details>

<details>
<summary><b>Network interfaces and drivers</b></summary>

The kernel represents each network device as a network interface with a name, such as `eth0` for Ethernet or `wlan0` for Wi-Fi. A device driver connects the interface to the real hardware. Programs never talk to the driver directly. They talk to the interface through sockets, and the kernel's network stack hands the data to the driver. Internally, the kernel identifies each interface by an index number rather than its name.

An interface can be up or down. `ip link` lists the interfaces and their state, and the same state appears as files under `/sys/class/net/`. The `ip` tool configures interfaces by sending messages to the kernel over netlink, a special socket family meant for configuration.

</details>

<details>
<summary><b>SocketCAN</b></summary>

SocketCAN is the CAN support built into the Linux kernel. It makes CAN look like any other network. Each CAN adapter becomes a network interface, such as `can0`. Programs open a socket in the `PF_CAN` family, and the `CAN_RAW` protocol gives them raw CAN frames. Before SocketCAN, each adapter maker shipped its own driver and its own programming interface, so code only worked with one brand of adapter. With SocketCAN, the same program works with any adapter that has a Linux driver, and several programs can share the bus at once. Kvaser's USB adapters, for example, use the `kvaser_usb` driver, which is part of the mainline kernel.

```mermaid
flowchart TB
    subgraph user["User space"]
        app1["program A"]
        app2["program B, e.g. candump"]
    end
    subgraph kernel["Kernel"]
        s1["CAN_RAW socket"]
        s2["CAN_RAW socket"]
        core["SocketCAN core"]
        drv["adapter driver, interface can0"]
    end
    subgraph hw["Hardware"]
        ad["USB-to-CAN adapter"] <--> bus["CAN bus"]
    end
    app1 <-->|"send() / read()"| s1
    app2 <-->|"send() / read()"| s2
    s1 <--> core
    s2 <--> core
    core <--> drv
    drv <-->|USB| ad
```

A frame sent by program A goes from its socket to the CAN core, through the driver and the adapter, onto the bus. A frame arriving from the bus goes up the same way and is handed to every socket whose filter accepts it.

A raw CAN socket reads and writes `struct can_frame`.

| Field | Contents |
|---|---|
| `can_id` | 32 bits. The 11-bit or 29-bit ID, plus three flag bits that mark an extended ID (`CAN_EFF_FLAG`), a remote frame (`CAN_RTR_FLAG`) and an error frame (`CAN_ERR_FLAG`). |
| `can_dlc` | The number of data bytes, 0 to 8. Newer kernels call this field `len`. |
| `data` | Up to 8 data bytes. |

```mermaid
packet-beta
0: "EFF"
1: "RTR"
2: "ERR"
3-31: "ID (11 bits standard, 29 bits extended)"
```

The picture shows `can_id` with its most significant bit first. A standard ID uses only the low 11 bits.

CAN FD, the faster successor of classic CAN, uses `struct canfd_frame` with up to 64 data bytes.

A `CAN_RAW` socket has a few options that are worth knowing.

| Option | Effect |
|---|---|
| `CAN_RAW_FILTER` | A list of ID and mask pairs. The socket only receives frames where `received_id & mask` equals `id & mask`. A mask of 0 lets every frame through. |
| `CAN_RAW_ERR_FILTER` | Selects which kinds of error frames the socket receives. |
| `CAN_RAW_JOIN_FILTERS` | A frame must match all the filters instead of any one of them. |
| `CAN_RAW_LOOPBACK` | Whether frames sent by this socket are also delivered to other sockets on the same computer. The kernel turns it on by default. |
| `CAN_RAW_RECV_OWN_MSGS` | Whether the socket receives its own frames. Off by default. |
| `CAN_RAW_FD_FRAMES` | Allows CAN FD frames on the socket. |

After a `read()`, the call `ioctl(fd, SIOCGSTAMP, ...)` returns the time at which the kernel received that frame.

</details>

<details>
<summary><b>Bringing up a CAN interface</b></summary>

A CAN interface needs its bitrate before it can start. The bitrate can only change while the interface is down.

```bash
sudo ip link set can0 up type can bitrate 500000   # set the bitrate and start the interface
ip -details -statistics link show can0             # state, bitrate and error counters
sudo ip link set can0 down                         # stop it
```

CAN controllers count transmit and receive errors. When the count climbs, a controller moves from error-active to error-passive, and finally to bus-off, where it stops sending entirely. This keeps a faulty node from jamming the bus.

```mermaid
stateDiagram-v2
    [*] --> ErrorActive
    ErrorActive --> ErrorPassive: error count above 127
    ErrorPassive --> ErrorActive: error count back to 127 or less
    ErrorPassive --> BusOff: transmit error count above 255
    BusOff --> ErrorActive: restart (manual or restart-ms)
```

`ip -details link show` displays the current state. Adding `restart-ms 100` to the `ip link set` command makes the driver restart on its own after a bus-off.

</details>

<details>
<summary><b>Virtual CAN interfaces</b></summary>

Linux can also create CAN interfaces with no hardware behind them, which is handy for testing.

```mermaid
flowchart LR
    subgraph v["vcan: one virtual bus"]
        a1["sender"] --> vc["vcan0"]
        vc -->|"only through loopback"| a2["other sockets"]
    end
    subgraph x["vxcan: a virtual cable"]
        b1["software under test"] <--> x0["vxcan0"]
        x0 <--> x1["vxcan1"]
        x1 <--> b2["candump / cansend<br/>playing the vehicle"]
    end
```

- **`vcan`** is a single virtual bus. A frame sent on it reaches the other sockets on the same computer through loopback. If the sender turns loopback off, the frame goes nowhere.
- **`vxcan`** is a pair of interfaces connected like a cable. A frame sent on one end comes out of the other end. One side can play the vehicle while the other side runs the real software. A pair can also connect two network namespaces, such as a container and its host.

```bash
# vcan
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set vcan0 up

# vxcan pair
sudo modprobe vxcan
sudo ip link add vxcan0 type vxcan peer name vxcan1
sudo ip link set vxcan0 up && sudo ip link set vxcan1 up
```

> [!WARNING]
> A sender with loopback off makes a plain `vcan` look dead. Its frames reach no other socket, so `candump vcan0` stays empty. Use a `vxcan` pair to test such a sender.

</details>

<details>
<summary><b>can-utils</b></summary>

The `can-utils` package has small command-line tools that work on any SocketCAN interface.

| Command | Use |
|---|---|
| `candump can0` | Print every frame that arrives. `-td` adds the time since the previous frame. |
| `cansend vcan0 101#010000DC05` | Send one frame, written as ID `#` data bytes in hex. On the shuttle, this one is a drive command in forward gear with no brake, no pedal and the steering centered. |
| `cansniffer can0` | Group frames by ID and highlight the bytes that change. Good for working out an unknown protocol. |
| `cangen can0` | Generate random or patterned traffic, for load tests. |

> [!WARNING]
> Send test frames on a virtual interface. On the real bus, a drive command moves the vehicle.

</details>

<details>
<summary><b>ros2_socketcan, the library</b></summary>

[`ros2_socketcan`](https://github.com/autowarefoundation/ros2_socketcan) from the Autoware Foundation bridges ROS 2 topics and SocketCAN, in both directions. On ROS 2 Humble it installs from apt as `ros-humble-ros2-socketcan`. It has two layers, a plain C++ library around the socket calls and two ROS 2 nodes on top of it.

| Function or class | What it does |
|---|---|
| `bind_can_socket(interface, enable_fd, enable_loopback)` | Opens a `PF_CAN` / `SOCK_RAW` / `CAN_RAW` socket and makes it non-blocking. Looks up the interface index with `ioctl(SIOCGIFINDEX)`, binds the socket to it, and sets the loopback and CAN FD options. |
| `SocketCanSender::send(data, length, id, timeout)` | Waits with `select()` until the socket can take a frame, fills a `struct can_frame` and calls `send()`. `send_fd()` does the same for CAN FD. |
| `SocketCanReceiver::receive(data, timeout)` | Waits with `select()` until a frame arrives, reads one `struct can_frame`, and fetches its kernel timestamp with `ioctl(SIOCGSTAMP)`. Throws `SocketCanTimeout` if nothing arrives in time. |
| `SocketCanReceiver::SetCanFilters(filters)` | Parses a filter string and applies the filter, error-filter and join options. |
| `CanId` | Packs the ID and the extended, remote and error flags into the 32-bit `can_id`, and unpacks them again on receive. |

The filter string uses the same syntax as `candump`. Entries are separated by commas. `id:mask` is a normal filter, `id~mask` an inverted one, `#mask` sets the error mask, and `j` joins the filters. The default `0:0` lets every frame through.

</details>

<details>
<summary><b>ros2_socketcan, the nodes</b></summary>

```mermaid
flowchart LR
    pub["any node"] -->|"to_can_bus<br/>(can_msgs/Frame)"| snd["socket_can_sender_node"]
    snd -->|"send()"| k["SocketCAN interface"]
    k -->|"read()"| rcv["socket_can_receiver_node"]
    rcv -->|"from_can_bus<br/>(can_msgs/Frame)"| sub["any node"]
```

| Node | Topic | Main parameters (defaults) |
|---|---|---|
| `socket_can_sender_node` | subscribes to `to_can_bus` | `interface` (`can0`), `timeout_sec` (0.01), `enable_frame_loopback` (false), `enable_can_fd` (false) |
| `socket_can_receiver_node` | publishes `from_can_bus` | `interface` (`can0`), `interval_sec` (0.01), `filters` (`0:0`), `use_bus_time` (false), `warn_on_receive_timeout` (true), `enable_can_fd` (false) |

The sender converts each incoming message into a `CanId` and calls `send()`. If a send fails, it logs a warning at most once per second and drops that frame. The receiver runs its own thread, which loops on `receive()` and publishes every frame it gets. Each published frame is stamped with the current ROS time, or with the kernel's receive time when `use_bus_time` is on. On a bus with no traffic, the receiver warns about a receive timeout once per second, unless `warn_on_receive_timeout` is false.

Both are lifecycle nodes, also called managed nodes.

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure (open the socket)
    Inactive --> Active: activate (start moving frames)
    Active --> Inactive: deactivate
    Inactive --> Unconfigured: cleanup
    Unconfigured --> Finalized: shutdown
    Inactive --> Finalized: shutdown
    Active --> Finalized: shutdown
```

A lifecycle node starts unconfigured, opens its resources in the configure step, and only does its job once it is activated. Here, configure opens the socket and activate starts moving frames. The launch file `socket_can_bridge.launch.xml` starts both nodes and steps them through configure and activate automatically.

</details>

<details>
<summary><b>When the interface is missing or down</b></summary>

The two failure cases behave differently, and the difference matters on a vehicle.

```mermaid
flowchart TD
    start["configure"] --> idx{"interface exists?"}
    idx -->|no| fail["ioctl(SIOCGIFINDEX) fails<br/>configure fails, nodes never activate"]
    idx -->|yes| bind["socket binds, nodes activate"]
    bind --> up{"interface up?"}
    up -->|yes| ok["frames flow"]
    up -->|no| down["every send fails with 'Network is down'<br/>logged once per second"]
```

- **The interface is missing,** for example because the adapter is unplugged. `ioctl(SIOCGIFINDEX)` fails, so configure fails with `Failed to set CAN socket name via ioctl()`. The nodes never activate, and the problem is obvious at startup.
- **The interface exists but is down,** for example because `ip link set can0 up` was forgotten after a reboot. The socket still binds, so the nodes start normally. Every send then fails with `Network is down`, which is only logged once per second. The software keeps running against a dead link.

> [!CAUTION]
> An interface that is down still lets the nodes start, so the software drives a dead link. Check `ip link show can0` (or `/sys/class/net/can0/operstate`) before driving.

</details>

## In our stack

The shuttle's board computer connects to the bus through a Kvaser USB-to-CAN adapter, which appears as `can0` at 500 kbit/s. We bring it up once per boot. The stack runs ros2_socketcan's bridge launch with its defaults, so loopback stays off. The trajectory controller publishes the frames that [[dbw_interface]] builds on `/to_can_bus`, and the sender writes them to `can0`. For testing without the shuttle we use a `vxcan` pair.

[[dbw_interface]] has the details. It covers which frames go out, their bytes, the path from the topic to the wire, how we test it, and what happens when `can0` is down.

## References

- Linux kernel documentation, "SocketCAN - Controller Area Network": https://docs.kernel.org/networking/can.html
- Linux man pages for `socket(2)`, `socket(7)` and `select(2)`: https://man7.org/linux/man-pages/
- can-utils: https://github.com/linux-can/can-utils
- ros2_socketcan: https://github.com/autowarefoundation/ros2_socketcan
- ROS 2 design article on managed (lifecycle) nodes: https://design.ros2.org/articles/node_lifecycle.html
