# GNSS RTK and Octane

> How the shuttle gets its global position, heading and speed from two RTK GNSS beacons, reported through Mcity's Octane server. Layer: Hardware. Code: [`nift_sensor/beacon_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/beacon_node.py)

## Functionality

To travel anywhere, a traveller first has to know where they are. The same holds for an autonomous vehicle. The shuttle needs its global position, its heading and its speed, both to plan waypoints toward a goal and to follow them. It carries two GNSS beacons, one at the front and one at the rear, and Mcity's Octane server reports their positions. `beacon_node` turns those reports into three ROS 2 topics, `/gnss/fix`, `/gnss/heading_deg` and `/gnss/vel`, for `shuttle_tf_node`, `waypoint_node` and `trajectory_controller`.

## Concepts

<details>
<summary><b>How GNSS positioning works</b></summary>

A Global Navigation Satellite System (GNSS) uses satellites to provide global position and time. GPS is the best known one. Galileo, GLONASS and BeiDou are others, and most modern receivers use several of them at once.

Each satellite regularly broadcasts its own position and the time. A receiver picks up the signals of several satellites. For each one, it recovers the transmitted information and measures how long the signal took to arrive. The travel time, multiplied by the speed of light, gives the distance to that satellite. This distance is called a pseudorange, because the receiver's own clock is not exact and adds the same unknown error $\delta t$ to every measurement.

$$
\rho_i = \lVert \mathbf{s}_i - \mathbf{r} \rVert + c\,\delta t
$$

Here $\mathbf{s}_i$ is the position of satellite $i$, $\mathbf{r}$ is the receiver's position and $c$ is the speed of light. There are four unknowns, the three coordinates of $\mathbf{r}$ and the clock error $\delta t$. So the receiver needs at least four satellites to solve for its position.

The satellites' own position and clock errors are very small. Still, together with signal delays in the atmosphere and reflections off buildings, these small errors add up to significant deviations in the computed position ([Basic GNSS concepts](https://novatel.com/an-introduction-to-gnss/basic-concepts)). A standalone receiver is typically accurate to a few metres. That is fine for a phone map, but not for keeping a vehicle inside its lane.

</details>

<details>
<summary><b>RTK corrections</b></summary>

Real-Time Kinematic (RTK) positioning uses carrier-based ranging to reduce and remove the GNSS errors that a base station and a rover have in common. The base station sits still at a precisely surveyed position. The rover is the receiver that moves, which on the shuttle is each GNSS beacon.

```mermaid
flowchart LR
    sat["GNSS satellites"] -->|signals| base["Base station<br/>(known position)"]
    sat -->|signals| rover["Rover<br/>(beacon on the shuttle)"]
    base -->|corrections in real time| rover
    rover --> pos["Position to<br/>about 1 to 2 cm"]
```

GNSS satellites transmit a radio frequency sine wave called the **carrier**. For GPS L1, one cycle of the carrier is about 19 cm long. A normal receiver measures its range from a code that is modulated onto the carrier, which is good to about a metre. RTK instead measures the range by counting the carrier cycles between the satellite and the receiver, which is far more precise. The fraction of the last cycle is easy to measure. The whole number of cycles, called the integer ambiguity, is not.

The base station sees almost the same satellite orbit, clock and atmosphere errors as a rover nearby. So it sends its own measurements, or corrections computed from them, to the rover in real time. The rover combines both sets of measurements so that the shared errors cancel out. It then finds the integer number of cycles with [ambiguity resolution](https://novatel.com/an-introduction-to-gnss/resolving-errors/pseudorange-carrier-phase) and computes its position from the corrected carrier ranges.

The result depends on whether the ambiguities are solved.

- **Fixed solution:** every ambiguity is resolved to a whole number. The position is accurate to about 1 to 2 cm.
- **Float solution:** the ambiguities are only estimated as real numbers. The position is accurate to decimetres. A receiver is usually in float right after it starts, or after it loses sight of satellites, for example under trees or next to tall buildings.

The corrections reach the rover over a radio link or over the internet. Accuracy slowly gets worse with the distance between the rover and the base station, by roughly 1 mm per km, so RTK works best within a few tens of kilometres of the base.

</details>

<details>
<summary><b>Heading from two antennas</b></summary>

One antenna tells where the vehicle is, but not which way it faces. Two antennas on the vehicle's centre line solve that. The vector from the rear antenna to the front antenna points where the shuttle faces.

Over the short distance between the antennas, the Earth is flat enough to treat latitude and longitude differences as distances on a plane. With $\varphi$ for latitude, $\lambda$ for longitude (both in radians), $\bar\varphi$ for the mean latitude of the two antennas and $R = 6371$ km for the Earth's radius, the offset from rear to front is

$$
\Delta x = (\lambda_f - \lambda_r)\cos\bar\varphi \cdot R, \qquad \Delta y = (\varphi_f - \varphi_r) \cdot R
$$

with $\Delta x$ pointing east and $\Delta y$ pointing north. The compass heading is then

$$
\psi = \operatorname{atan2}(\Delta x, \Delta y)
$$

shifted into the range 0° to 360°. The arguments are in the order $(\Delta x, \Delta y)$ on purpose. That makes 0° point north and 90° point east, like a compass. The usual math order $(\Delta y, \Delta x)$ would give an angle measured from east instead.

This method has two big advantages over a heading taken from motion, also called course over ground.

- It works while the shuttle stands still. Course over ground needs the vehicle to move, and it gets noisy at low speed.
- It shows the way the body points, even when the shuttle reverses.

The heading is only as good as the two positions. With antennas $L$ apart and a position error $\sigma$ on each, the heading error is roughly $\sqrt{2}\,\sigma / L$ radians. With antennas 2 m apart and 1 cm of error on each, that is about 0.4°. A longer baseline gives a better heading.

</details>

<details>
<summary><b>Latitude, longitude and WGS-84</b></summary>

GNSS reports positions as latitude, longitude and height on the WGS-84 model of the Earth. WGS-84 describes the Earth as an ellipsoid, a sphere slightly flattened at the poles, together with a coordinate system fixed to it.

- **Latitude** is the angle north (positive) or south (negative) of the equator, from −90° to 90°.
- **Longitude** is the angle east (positive) or west (negative) of the prime meridian through Greenwich, from −180° to 180°. Mcity, in Michigan, sits near 42.3° N and 83.7° W, so its longitude is negative.
- **Height** is measured above the ellipsoid. The elevation on a map is measured above mean sea level instead, and the two can differ by tens of metres.

Degrees are angles, not distances. One degree of latitude is always about 111 km. One degree of longitude is about 111 km at the equator, but the meridians meet at the poles, so it shrinks with the cosine of the latitude. At Mcity it is about 82 km. That is why the heading formula above multiplies the longitude difference by $\cos\bar\varphi$.

| Step | North–south distance | East–west distance at Mcity |
|---|---|---|
| 0.001° | 111 m | 82 m |
| 0.00001° | 1.1 m | 0.82 m |
| 0.0000001° | 1.1 cm | 0.82 cm |

Centimetre-level RTK positions therefore need about seven decimal places. A 64-bit float, which ROS uses for latitude and longitude, has plenty of room for that.

</details>

<details>
<summary><b>Octane and socket.io</b></summary>

Octane is Mcity's data server for its test facility. Among other things, it streams live position updates for tracked GNSS beacons and parsed V2X messages from vehicles' onboard units. A client receives this stream over socket.io.

socket.io is a library and protocol for real-time messaging between a client and a server. It normally runs on top of a WebSocket. A WebSocket starts as an ordinary HTTP request, then upgrades the connection into a two-way channel where either side can send a message at any time. socket.io adds several features on top.

- **Events:** every message has an event name and a JSON payload, such as `beacon_update` with a beacon's latest position.
- **Namespaces:** one connection can carry several separate channels of events, each named like a path, such as `/octane`.
- **Reconnection:** the client reconnects automatically when the connection drops.
- **Fallback:** if a WebSocket isn't possible, it falls back to HTTP long-polling.

Octane uses events to control the session too. The client sends an `auth` event with its API key, waits for `auth_ok`, then sends `join` events to subscribe to the data channels it wants.

> [!NOTE]
> **Two kinds of sockets.** The shuttle uses a "socket" for both its GNSS data and its CAN bus, but they work at very different levels. Both end up as kernel sockets, as described in [[SocketCAN on Linux]].
>
> | | SocketCAN | WebSocket (under socket.io) |
> |---|---|---|
> | What it is | The kernel's CAN networking | An application protocol over TCP ([RFC 6455](https://datatracker.ietf.org/doc/html/rfc6455)) |
> | Kernel socket | `PF_CAN`, `SOCK_RAW`, `CAN_RAW` | `AF_INET`, `SOCK_STREAM` (a TCP connection) |
> | Address | A network interface, such as `can0` | A host and a port, given as a URL |
> | Unit of data | A CAN frame with an ID and up to 8 bytes | A text or binary message of any size |
> | Who receives it | Every node on the bus | Only the other end of the connection |
> | Reach | One physical bus inside the vehicle | Anywhere on an IP network |

</details>

## Design

### Configuration

`beacon_node` reads its connection settings from environment variables. They usually come from a `.env` file, which the node finds by searching upward from its own folder. [`.env_example`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/.env_example) lists every variable with an empty value.

| Variable | Meaning |
|---|---|
| `MCITY_OCTANE_KEY` | API key for Octane. The node refuses to start without it. |
| `MCITY_OCTANE_SERVER` | Octane server URL |
| `MCITY_OCTANE_NAMESPACE` | socket.io namespace, `/octane` by default |
| `MCITY_FRONT_BEACON_ID` | ID of the front beacon |
| `MCITY_REAR_BEACON_ID` | ID of the rear beacon |

> [!IMPORTANT]
> Never commit a filled-in `.env`. Copy `.env_example` to `.env` and put the real values there. Git ignores `.env`.

### Connecting to Octane

```mermaid
sequenceDiagram
    participant B as beacon_node
    participant O as Octane server
    B->>O: connect to the /octane namespace
    B->>O: auth (API key)
    O-->>B: auth_ok
    B->>O: join channel "beacon"
    B->>O: join channel "v2x_obu_parsed"
    loop live updates
        O-->>B: beacon_update / v2x_BSM
    end
```

When the connection drops, the client keeps trying to reconnect with no limit, starting after one second and waiting a little longer between later tries. Each reconnect runs the same handshake again, so the node authenticates and joins its channels without any extra code.

### Filtering and normalizing

Octane sends updates for every tracked beacon, and the node keeps only the two IDs from its configuration. The updates come in two formats, and the node converts both into one common record with an ID, a timestamp, latitude, longitude, elevation, speed and heading.

| Event | Channel | Format |
|---|---|---|
| `beacon_update` | `beacon` | Octane's beacon format, with the values under `state.dynamics` |
| `v2x_BSM` | `v2x_obu_parsed` | A flat SAE J2735 Basic Safety Message, the standard message that V2X vehicles broadcast |

Every update carries an `updated` timestamp. If an update repeats the timestamp of the previous one, it holds no new position, and the node keeps the time of the last real change. The stale gate below relies on that.

### Publishing

A 50 Hz timer publishes the latest pair of positions. It starts only once both beacons have reported at least once. All three topics use the sensor data QoS profile, which is best effort and keeps only the newest messages.

| Topic | Type | Content | Used by |
|---|---|---|---|
| `/gnss/fix` | `sensor_msgs/NavSatFix` | Position of the **front** antenna, in frame `gps` | `shuttle_tf_node` for the map pose, `waypoint_node` for the start of a route |
| `/gnss/heading_deg` | `std_msgs/Float64` | Compass heading of the rear to front vector, 0° = north, clockwise | `shuttle_tf_node` |
| `/gnss/vel` | `geometry_msgs/TwistStamped` | Speed in m/s in `twist.linear.x`, as reported by Octane | `trajectory_controller` for speed feedback |

- The timestamp is Octane's `updated` time for the front beacon. If it can't be parsed, the node uses its own clock.
- `/gnss/fix` uses the beacon's elevation as altitude when the update has one.
- Octane doesn't report the RTK solution type, so every fix is marked `STATUS_FIX`, with unknown covariance.
- `/gnss/vel` is published only when the update includes a speed.

`/gnss/fix` is the antenna's position, not the shuttle's centre. [[TF2 Frames]] shows how `shuttle_tf_node` moves it back to `base_link`.

### The stale gate

If Octane stops sending new positions, the timer would keep republishing the last ones at 50 Hz. Downstream, a frozen position would look exactly like a healthy one. The stale gate prevents that. When either beacon has gone `gnss_timeout_s` (0.5 s by default) without a new position, the node stops publishing all three topics. It starts again as soon as both beacons report a new position.

> [!WARNING]
> An Octane outage shows up as **silence** on `/gnss/*`, never as a frozen position. Every consumer must treat a missing message as "position unknown". The trajectory controller does this. When `/gnss/vel` stays silent for 0.3 s while driving, it brings the shuttle to a safe stop.

The node logs one warning when the data goes stale, with the age of each beacon's last position, and one info line when it recovers.

### Diagnostics

The node reports its health through ROS diagnostics under the name `GNSS Interface`.

| Level | Message | Meaning |
|---|---|---|
| OK | `Connected to RTK Server` | Connected and receiving fresh data |
| ERROR | `Connected, but beacon data STALE` | Connected, but the stale gate is closed |
| ERROR | `DISCONNECTED from Server` | No socket.io connection |

### Simulation

With the parameter `use_sim_mode` set to `true`, the node doesn't connect to Octane. It subscribes to two `NavSatFix` topics from the Gazebo GPS plugin instead, `/gps/data_1` for the front antenna and `/gps/data_2` for the rear. An `ApproximateTimeSynchronizer` pairs messages whose timestamps are within 0.1 s of each other. The simulator gives no speed, so the node estimates it from two consecutive front fixes, with the haversine distance between them divided by the time between them. Both modes then share the same publishing code.

The CARLA simulation, which will be published later, takes a different approach. It runs an emulator that speaks Octane's socket.io protocol, so `beacon_node` runs in its real mode, unchanged.

### Running it

```bash
ros2 run nift_sensor beacon_node                                 # real mode, needs .env
ros2 run nift_sensor beacon_node --ros-args -p use_sim_mode:=true  # Gazebo mode
ros2 topic hz /gnss/fix                                          # about 50 Hz while data is fresh
```

## References

- NovAtel, "An Introduction to GNSS": https://novatel.com/an-introduction-to-gnss
- NovAtel, "Basic GNSS concepts": https://novatel.com/an-introduction-to-gnss/basic-concepts
- NovAtel, "Pseudorange and carrier phase": https://novatel.com/an-introduction-to-gnss/resolving-errors/pseudorange-carrier-phase
- World Geodetic System (WGS-84): https://en.wikipedia.org/wiki/World_Geodetic_System
- socket.io documentation: https://socket.io/docs/v4/
- python-socketio documentation: https://python-socketio.readthedocs.io
- RFC 6455, "The WebSocket Protocol": https://datatracker.ietf.org/doc/html/rfc6455
- Mcity Octane examples: https://github.com/mcity/Mcity-octane-examples
- SAE J2735, V2X communications message set dictionary: https://www.sae.org/standards/content/j2735_202309/
