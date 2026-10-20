# GNSS RTK

> How satellites, a base station and two antennas give a vehicle its position to a few centimetres and its heading, and how a server like Octane streams that data. Used by: [[beacon_node]], [[localization_node]]

To travel anywhere, a traveller first has to know where they are. The same holds for an autonomous vehicle. It needs its global position, its heading and its speed, both to plan a route toward a goal and to follow it. Satellite navigation gives the position. RTK corrections make it precise enough for a lane. A second antenna gives the heading.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/gnss_rtk-overview-dark.svg">
  <img alt="Satellites give a position, RTK corrections make it precise, a second antenna adds heading" src="images/diagrams/gnss_rtk-overview-light.svg">
</picture>

A receiver on its own is accurate to a few metres. With RTK corrections the position is accurate to 1 to 2 cm. The heading from two antennas works even while the vehicle stands still.

## 1. Concepts

<details>
<summary><b>How GNSS positioning works</b></summary>

A Global Navigation Satellite System (GNSS) uses satellites to provide global position and time. GPS is the best known one. Galileo, GLONASS and BeiDou are others, and most modern receivers use several of them at once.

Each satellite regularly broadcasts its own position and the time. A receiver picks up the signals of several satellites. For each one, it recovers the transmitted information and measures how long the signal took to arrive. The travel time, multiplied by the speed of light, gives the distance to that satellite. This distance is called a pseudorange, because the receiver's own clock is not exact and adds the same unknown error $`\delta t`$ to every measurement.

$`\displaystyle \rho_i = \lVert \mathbf{s}_i - \mathbf{r} \rVert + c\,\delta t`$

Here $`\mathbf{s}_i`$ is the position of satellite $`i`$, $`\mathbf{r}`$ is the receiver's position and $`c`$ is the speed of light. There are four unknowns, the three coordinates of $`\mathbf{r}`$ and the clock error $`\delta t`$. So the receiver needs at least four satellites to solve for its position.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/gnss_rtk-pseudorange-dark.svg">
  <img alt="Four pseudoranges give four equations for x, y, z and the clock error" src="images/diagrams/gnss_rtk-pseudorange-light.svg">
</picture>

The satellites' own position and clock errors are very small. Still, together with signal delays in the atmosphere and reflections off buildings, these small errors add up to significant deviations in the computed position ([Basic GNSS concepts](https://novatel.com/an-introduction-to-gnss/basic-concepts)). A standalone receiver is typically accurate to a few metres. That is fine for a phone map, but not for keeping a vehicle inside its lane.

</details>

<details>
<summary><b>RTK corrections</b></summary>

Real-Time Kinematic (RTK) positioning uses carrier-based ranging to reduce and remove the GNSS errors that a base station and a rover have in common. The base station sits still at a precisely surveyed position. The rover is the receiver that moves, for example a GNSS beacon on a vehicle.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/gnss_rtk-corrections-dark.svg">
  <img alt="The base station sends corrections so the rover can cancel the shared errors" src="images/diagrams/gnss_rtk-corrections-light.svg">
</picture>

GNSS satellites transmit a radio frequency sine wave called the **carrier**. For GPS L1, one cycle of the carrier is about 19 cm long. A normal receiver measures its range from a code that is modulated onto the carrier, which is good to about a metre. RTK instead measures the range by counting the carrier cycles between the satellite and the receiver, which is far more precise. The fraction of the last cycle is easy to measure. The whole number of cycles, called the integer ambiguity, is not.

The base station sees almost the same satellite orbit, clock and atmosphere errors as a rover nearby. So it sends its own measurements, or corrections computed from them, to the rover in real time. The rover combines both sets of measurements so that the shared errors cancel out. It then finds the integer number of cycles with [ambiguity resolution](https://novatel.com/an-introduction-to-gnss/resolving-errors/pseudorange-carrier-phase) and computes its position from the corrected carrier ranges.

The result depends on whether the ambiguities are solved.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/gnss_rtk-states-dark.svg">
  <img alt="RTK solution states: single, float and fixed" src="images/diagrams/gnss_rtk-states-light.svg">
</picture>

- **Single solution.** No corrections reach the receiver. The position is accurate to a few metres.
- **Fixed solution.** Every ambiguity is resolved to a whole number. The position is accurate to about 1 to 2 cm.
- **Float solution.** The ambiguities are only estimated as real numbers. The position is accurate to decimetres. A receiver is usually in float right after it starts, or after it loses sight of satellites, for example under trees or next to tall buildings.

The corrections reach the rover over a radio link or over the internet. Accuracy slowly gets worse with the distance between the rover and the base station, by roughly 1 mm per km, so RTK works best within a few tens of kilometres of the base.

</details>

<details>
<summary><b>Heading from two antennas</b></summary>

One antenna tells where the vehicle is, but not which way it faces. Two antennas on the vehicle's centre line solve that. The vector from the rear antenna to the front antenna points where the vehicle faces.

Over the short distance between the antennas, the Earth is flat enough to treat latitude and longitude differences as distances on a plane. With $`\varphi`$ for latitude, $`\lambda`$ for longitude (both in radians), $`\bar\varphi`$ for the mean latitude of the two antennas and $`R = 6371`$ km for the Earth's radius, the offset from rear to front is

$`\displaystyle \Delta x = (\lambda_f - \lambda_r)\cos\bar\varphi \cdot R, \qquad \Delta y = (\varphi_f - \varphi_r) \cdot R`$

with $`\Delta x`$ pointing east and $`\Delta y`$ pointing north. The compass heading is then

$`\displaystyle \psi = \operatorname{atan2}(\Delta x, \Delta y)`$

shifted into the range 0° to 360°. The arguments are in the order $`(\Delta x, \Delta y)`$ on purpose. That makes 0° point north and 90° point east, like a compass. The usual math order $`(\Delta y, \Delta x)`$ would give an angle measured from east instead.

This method has two big advantages over a heading taken from motion, also called course over ground.

- It works while the vehicle stands still. Course over ground needs the vehicle to move, and it gets noisy at low speed.
- It shows the way the body points, even when the vehicle reverses.

The heading is only as good as the two positions. With antennas $`L`$ apart and a position error $`\sigma`$ on each, the heading error is roughly $`\sqrt{2}\,\sigma / L`$ radians. With antennas 2 m apart and 1 cm of error on each, that is about 0.4°. A longer baseline gives a better heading.

</details>

<details>
<summary><b>Latitude, longitude and WGS-84</b></summary>

GNSS reports positions as latitude, longitude and height on the WGS-84 model of the Earth. WGS-84 describes the Earth as an ellipsoid, a sphere slightly flattened at the poles, together with a coordinate system fixed to it.

- **Latitude** is the angle north (positive) or south (negative) of the equator, from −90° to 90°.
- **Longitude** is the angle east (positive) or west (negative) of the prime meridian through Greenwich, from −180° to 180°. Mcity, in Michigan, sits near 42.3° N and 83.7° W, so its longitude is negative.
- **Height** is measured above the ellipsoid. The elevation on a map is measured above mean sea level instead, and the two can differ by tens of metres.

Degrees are angles, not distances. One degree of latitude is always about 111 km. One degree of longitude is about 111 km at the equator, but the meridians meet at the poles, so it shrinks with the cosine of the latitude. At Mcity it is about 82 km. That is why the heading formula above multiplies the longitude difference by $`\cos\bar\varphi`$.

| Step | North–south distance | East–west distance at Mcity |
|---|---|---|
| 0.001° | 111 m | 82 m |
| 0.00001° | 1.1 m | 0.82 m |
| 0.0000001° | 1.1 cm | 0.82 cm |

Centimetre-level RTK positions therefore need about seven decimal places. A 64-bit float, which ROS uses for latitude and longitude, has plenty of room for that.

A planner wants flat x and y in metres rather than angles. [[Coordinate Frames and TF2]] explains how a map projection such as UTM does that conversion.

</details>

<details>
<summary><b>Octane and socket.io</b></summary>

Octane is Mcity's data server for its test facility. Among other things, it streams live position updates for tracked GNSS beacons and parsed V2X messages from vehicles' onboard units. A client receives this stream over socket.io.

socket.io is a library and protocol for real-time messaging between a client and a server. It normally runs on top of a WebSocket. A WebSocket starts as an ordinary HTTP request, then upgrades the connection into a two-way channel where either side can send a message at any time.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/gnss_rtk-websocket-dark.svg">
  <img alt="A WebSocket starts as an HTTP request and upgrades to a two-way channel" src="images/diagrams/gnss_rtk-websocket-light.svg">
</picture>

socket.io adds several features on top. The layers stack like this, from the top down.

| Layer | Adds |
|---|---|
| Application events | Octane's own events, such as `beacon_update`, `auth` and `join` |
| socket.io | Events, namespaces and reconnection |
| Engine.IO | The choice of transport, heartbeats and the fallback |
| WebSocket ([RFC 6455](https://datatracker.ietf.org/doc/html/rfc6455)), or HTTP long-polling | The two-way channel |
| TCP/IP | A reliable stream of bytes |

- **Events.** Every message has an event name and a JSON payload, such as `beacon_update` with a beacon's latest position.
- **Namespaces.** One connection can carry several separate channels of events, each named like a path, such as `/octane`.
- **Reconnection.** The client reconnects automatically when the connection drops.
- **Fallback.** If a WebSocket isn't possible, it falls back to HTTP long-polling.

Octane uses events to control the session too. The client sends an `auth` event with its API key, waits for `auth_ok`, then sends `join` events to subscribe to the data channels it wants. The updates come in two formats, Octane's own beacon format and the SAE J2735 Basic Safety Message, the standard message that V2X vehicles broadcast.

> [!NOTE]
> **Two kinds of sockets.** The shuttle uses a "socket" for both its GNSS data and its CAN bus, but they work at very different levels. Both end up as kernel sockets, as described in [[SocketCAN]].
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

## 2. In our stack

The shuttle carries two RTK GNSS beacons, one at the front and one at the rear, on its centre line. It doesn't talk to the receivers directly. Mcity's Octane server tracks both beacons and streams their positions over socket.io. [[beacon_node]] connects to Octane, keeps the two beacon IDs it cares about, and publishes the front position, the two-antenna heading and the speed on `/gnss/*`.

A few choices we made are worth knowing.

- The heading comes from the two antennas with the flat-Earth formula above, so it is valid while the shuttle stands still.
- Octane doesn't tell us whether a fix is RTK fixed or float, so every fix is marked as a plain fix with unknown covariance.
- Octane reports the speed in knots, which we measured on the shuttle. `beacon_node` converts it to m/s before it publishes `/gnss/vel`.
- Octane relays faster than the receivers measure, so many deliveries repeat a position. `beacon_node` checks every delivery and drops late, stuck and inconsistent positions before they reach the pose.
- An outage shows up as silence on `/gnss/*`, never as a frozen position.

[[shuttle_tf_node]] then projects the front antenna position onto the flat map and moves it back to `base_link`, midway between the axles. [[localization_node]] instead fuses both antennas in a filter that predicts the pose to now and bridges short gaps. The details are on those node pages.

## 3. References

- NovAtel, "An Introduction to GNSS": https://novatel.com/an-introduction-to-gnss
- NovAtel, "Basic GNSS concepts": https://novatel.com/an-introduction-to-gnss/basic-concepts
- NovAtel, "Pseudorange and carrier phase": https://novatel.com/an-introduction-to-gnss/resolving-errors/pseudorange-carrier-phase
- World Geodetic System (WGS-84): https://en.wikipedia.org/wiki/World_Geodetic_System
- socket.io documentation: https://socket.io/docs/v4/
- python-socketio documentation: https://python-socketio.readthedocs.io
- RFC 6455, "The WebSocket Protocol": https://datatracker.ietf.org/doc/html/rfc6455
- Mcity Octane examples: https://github.com/mcity/Mcity-octane-examples
- SAE J2735, V2X communications message set dictionary: https://www.sae.org/standards/content/j2735_202309/
