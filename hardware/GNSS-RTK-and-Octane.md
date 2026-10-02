# GNSS RTK and Octane

> One-line summary. Layer: Hardware. Code: [`nift_sensor/beacon_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/beacon_node.py)

## Functionality

<!-- Why the shuttle needs a global position, a heading and a speed. Where they come from: two GNSS beacons on the shuttle, reported through Mcity's Octane server. Which topics beacon_node publishes (/gnss/fix, /gnss/heading_deg, /gnss/vel) and who uses them (shuttle_tf_node, waypoint_node, trajectory_controller). -->

## Concepts

<!-- One <details> block per topic. Draft into the ones you want and delete the rest. -->

<details>
<summary><b>How GNSS positioning works</b></summary>

<!-- Satellites broadcast their position and the time. A receiver measures its distance to several satellites and solves for its own position. Typical accuracy, and the main error sources (clocks, the atmosphere, reflections). -->

</details>

<details>
<summary><b>RTK corrections</b></summary>

<!-- A base station at a known position sees the same errors and sends corrections. Carrier-phase measurements. Centimetre accuracy. Fix versus float solutions. -->

</details>

<details>
<summary><b>Heading from two antennas</b></summary>

<!-- The vector from the rear antenna to the front antenna points where the shuttle faces. This works even when the shuttle stands still, unlike a heading taken from motion. beacon_node's math, which fits a math block:
dx = Δlon · cos(mean latitude) · R,  dy = Δlat · R,  heading = atan2(dx, dy),
in compass degrees (0 = North, clockwise), with R the Earth's radius. -->

</details>

<details>
<summary><b>Latitude, longitude and WGS-84</b></summary>

<!-- What the coordinates mean, why degrees aren't metres, and why one degree of longitude shrinks with cos(latitude). -->

</details>

<details>
<summary><b>Octane and socket.io</b></summary>

<!-- Octane is Mcity's server that streams the positions of tracked beacons. socket.io is a messaging protocol on top of WebSocket, with namespaces, events and channels. A client connects, authenticates with an API key, joins a channel, then receives beacon_update events. -->

</details>

## Design

<!-- How beacon_node implements it.
- Configuration through environment variables or a .env file. .env_example lists the variables. Real values are never committed.
- Connect, send auth, wait for auth_ok, then join the beacon and v2x_obu_parsed channels.
- Keep only the updates from the shuttle's two beacon IDs, and normalize the two payload schemas into one.
- A 50 Hz timer publishes /gnss/fix (front antenna), /gnss/heading_deg and /gnss/vel once both beacons have reported.
- The stale gate. /gnss/* goes silent while either beacon has had no new position for gnss_timeout_s (0.5 s), so an Octane outage shows up downstream as silence instead of a frozen position. One warning when it goes stale, one info line when it recovers. An alert block fits here.
- Diagnostics.
- Testing without Mcity. The CARLA simulation runs an emulator that speaks the same protocol, so beacon_node runs unchanged.
-->

## References

<!-- Candidates (check each link before keeping it):
- python-socketio documentation: https://python-socketio.readthedocs.io
- Mcity Octane examples: https://github.com/mcity/Mcity-octane-examples
- NovAtel, "An Introduction to GNSS": https://novatel.com/an-introduction-to-gnss
-->
