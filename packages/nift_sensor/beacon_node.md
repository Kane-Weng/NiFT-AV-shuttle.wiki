# beacon_node

> Reads the shuttle's front and rear RTK GNSS beacons from Mcity's Octane server and publishes position, heading and speed. Package: [[nift_sensor]]. Code: [`nift_sensor/beacon_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py)

## 1. Functionality

The shuttle needs its global position, its heading and its speed, both to plan a route toward a goal and to follow it. It carries two GNSS beacons, one at the front and one at the rear, and Mcity's Octane server reports their positions. `beacon_node` turns those reports into three ROS 2 topics, `/gnss/fix`, `/gnss/heading_deg` and `/gnss/vel`, for `shuttle_tf_node`, `waypoint_node` and the trajectory controller.

The node also guards against a quiet failure. If Octane stops sending new positions, the node stops publishing instead of repeating the last ones. Downstream nodes then see silence, which they can detect, rather than a frozen position that looks healthy.

GNSS, RTK, the two-antenna heading and socket.io are explained in [[GNSS RTK]]. This page covers how the node uses them.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-interfaces-dark.svg">
  <img alt="beacon_node reads Octane and publishes position, heading and speed" src="images/diagrams/beacon_node-interfaces-light.svg">
</picture>

<details>
<summary>All 5 inputs and outputs, with types and rates</summary>

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | Octane `/octane` namespace | socket.io events | as Octane sends them | `beacon_update` and `v2x_BSM` for every tracked beacon |
| out | `/gnss/fix` | `sensor_msgs/NavSatFix` | 50 Hz while fresh | Position of the **front** antenna, in frame `gps` |
| out | `/gnss/heading_deg` | `std_msgs/Float64` | 50 Hz while fresh | Compass heading of the rear to front vector, 0° = north, clockwise |
| out | `/gnss/vel` | `geometry_msgs/TwistStamped` | 50 Hz while fresh | Speed in m/s in `twist.linear.x`, as reported by Octane |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Health under the name `GNSS Interface` |

</details>

All three `/gnss/*` topics use the sensor data QoS profile, which is best effort and keeps only the newest messages ([L146-L150](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L146-L150)). A subscriber must use a compatible profile, or it receives nothing.

## 3. Design

The node has two halves that share one dictionary. The socket.io client runs in its own thread and stores the newest update per beacon. A 50 Hz ROS timer reads that dictionary and publishes. A lock keeps the two from touching the dictionary at the same time.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-threads-dark.svg">
  <img alt="Two threads share the latest beacon records under a lock" src="images/diagrams/beacon_node-threads-light.svg">
</picture>

### 3.1 Connecting to Octane

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-octane-dark.svg">
  <img alt="Connecting, authenticating and reconnecting to Octane" src="images/diagrams/beacon_node-octane-light.svg">
</picture>

At startup the node loads its settings from `.env`, then connects with a `socketio.Client` ([L187-L214](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L187-L214)). The `connect` handler sends `auth` with the API key. The `auth_ok` handler joins the two data channels. Two more handlers pass every `beacon_update` and `v2x_BSM` event to `_handle_payload`.

When the connection drops, the client keeps trying to reconnect with no limit, starting after one second and waiting a little longer between later tries. Each reconnect fires the `connect` handler again, so the node authenticates and joins its channels without any extra code.

### 3.2 Filtering and normalizing

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-filter-dark.svg">
  <img alt="Each event is normalized to one record, filtered by beacon ID and stored" src="images/diagrams/beacon_node-filter-light.svg">
</picture>

Octane sends updates for every tracked beacon, and the node keeps only the two IDs from its configuration. The updates come in two formats, and [`normalize`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L75-L110) converts both into one common record with an ID, a timestamp, latitude, longitude, elevation, speed and heading.

| Event | Channel | Format |
|---|---|---|
| `beacon_update` | `beacon` | Octane's beacon format, with the values under `state.dynamics` |
| `v2x_BSM` | `v2x_obu_parsed` | A flat SAE J2735 Basic Safety Message, the standard message that V2X vehicles broadcast |

Every update carries an `updated` timestamp. If an update repeats the timestamp of the previous one, it holds no new position, and the node keeps the time of the last real change ([`_handle_payload`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L220-L233)). That receive time comes from the node's own clock, so the stale gate below never compares clocks from two machines.

### 3.3 Publishing

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-publish-dark.svg">
  <img alt="Each 20 ms tick publishes only when both beacons are fresh" src="images/diagrams/beacon_node-publish-light.svg">
</picture>

On each 20 ms tick, a 50 Hz timer publishes the latest pair of positions ([`_publish_latest`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L235-L274) and [`_publish_gnss`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L280-L320)). It publishes only once both beacons have reported at least once.

- `/gnss/fix` is the front antenna's position. Its timestamp is Octane's `updated` time for the front beacon. If that can't be parsed, the node uses its own clock.
- `/gnss/fix` uses the beacon's elevation as altitude when the update has one.
- Octane doesn't report the RTK solution type, so every fix is marked `STATUS_FIX`, with unknown covariance.
- `/gnss/heading_deg` comes from [`compute_heading_from_beacons`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L113-L134), the flat-Earth two-antenna formula in [[GNSS RTK]]. The heading Octane reports per beacon is not used.
- `/gnss/vel` is published only when the update includes a speed.

`/gnss/fix` is the antenna's position, not the shuttle's centre. [[shuttle_tf_node]] moves it back to `base_link`.

### 3.4 The stale gate

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-stale-gate-dark.svg">
  <img alt="The stale gate: waiting, fresh and stale" src="images/diagrams/beacon_node-stale-gate-light.svg">
</picture>

If Octane stops sending new positions, the timer would keep republishing the last ones at 50 Hz. Downstream, a frozen position would look exactly like a healthy one. The stale gate prevents that ([L243-L255](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L243-L255)). When either beacon has gone `gnss_timeout_s` (0.5 s by default) without a new position, the node stops publishing all three topics. It starts again as soon as both beacons report a new position.

The node logs one warning when the data goes stale, with the age of each beacon's last position, and one info line when it recovers.

> [!WARNING]
> An Octane outage shows up as **silence** on `/gnss/*`, never as a frozen position. Every consumer must treat a missing message as "position unknown". The trajectory controller does this. When `/gnss/vel` stays silent for 0.3 s while driving, it brings the shuttle to a safe stop.

### 3.5 Simulation

The node has no separate simulation mode. The CARLA simulation, which will be published later, runs an emulator that speaks Octane's socket.io protocol. Its launch files point the `MCITY_OCTANE_*` variables at the emulator, so `beacon_node` runs unchanged, with the same handshake, the same stale gate and the same publishing code.

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-config-dark.svg">
  <img alt="Where each setting acts on the pipeline" src="images/diagrams/beacon_node-config-light.svg">
</picture>

The connection settings come from environment variables, which act on the connection and the ID filter. They usually come from a `.env` file, which the node finds by searching upward from its own folder, falling back to the current directory ([L163-L185](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L163-L185)). [`.env_example`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/.env_example) lists every variable with an empty value. The one ROS parameter acts on the stale gate.

<details>
<summary>All 6 settings, with defaults</summary>

| Group | Name | Default | Meaning |
|---|---|---|---|
| Connection (env) | `MCITY_OCTANE_KEY` | none | API key for Octane. The node refuses to start without it |
| | `MCITY_OCTANE_SERVER` | `https://octane.invalid` | Octane server URL. The default is a placeholder that never resolves |
| | `MCITY_OCTANE_NAMESPACE` | `/octane` | socket.io namespace |
| Filter (env) | `MCITY_FRONT_BEACON_ID` | empty | ID of the front beacon |
| | `MCITY_REAR_BEACON_ID` | empty | ID of the rear beacon |
| Stale gate (ROS param) | `gnss_timeout_s` | 0.5 s | Stop publishing once either beacon has had no new position this long |

</details>

> [!IMPORTANT]
> Never commit a filled-in `.env`. Copy `.env_example` to `.env` and put the real values there. Git ignores `.env`.

## 5. Failure modes and health

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-health-dark.svg">
  <img alt="Diagnostics states of the GNSS interface" src="images/diagrams/beacon_node-health-light.svg">
</picture>

The node reports its health through ROS diagnostics under the name `GNSS Interface`, with hardware ID `gnss_beacon` ([L326-L334](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L326-L334)).

| Problem | What the node does | What you see |
|---|---|---|
| `MCITY_OCTANE_KEY` missing | Raises at startup | The node exits with `MCITY_OCTANE_KEY not set` |
| Server unreachable at startup | The first `connect` fails | The node exits with a connection error. Automatic reconnection only covers a connection that drops later |
| Connection drops while running | Reconnects with no limit, then authenticates and joins again | Diagnostics ERROR `DISCONNECTED`, then the stale gate closes until data flows again |
| Octane stops sending new positions | Stale gate closes after `gnss_timeout_s` | `/gnss/*` silent, one warning, diagnostics ERROR `STALE` |
| Update without a speed | Skips `/gnss/vel` for that tick | `/gnss/fix` and `/gnss/heading_deg` continue |
| Unparsable `updated` timestamp | Stamps with the node clock | No visible change |

> [!CAUTION]
> The stale gate only arms once both beacons have reported. If authentication is refused or a beacon ID is wrong, no data ever matches, `/gnss/*` stays silent and diagnostics still say `Connected to RTK Server`. When `/gnss/fix` is silent at startup, check the API key and both IDs first.

On <kbd>Ctrl</kbd>+<kbd>C</kbd> the node disconnects the socket before it shuts down ([L337-L358](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L337-L358)).

## 6. Running and testing

```bash
cp nift_sensor/.env_example nift_sensor/.env     # then fill in the values
ros2 run nift_sensor beacon_node
ros2 run nift_sensor beacon_node --ros-args -p gnss_timeout_s:=1.0
ros2 topic hz /gnss/fix                           # about 50 Hz while data is fresh
ros2 topic echo /gnss/heading_deg                 # 0 = north, 90 = east
```

The node logs `socket connected, sending auth`, then `auth_ok, joining channels beacon + v2x_obu_parsed` when the handshake works. The package tests are linters only (flake8, pep257, copyright). The node needs a live Octane server or the CARLA emulator to produce data.

## 7. Background

- [[GNSS RTK]] covers GNSS, RTK corrections, the two-antenna heading, WGS-84, Octane and socket.io.
- [[Coordinate Frames and TF2]] explains how [[shuttle_tf_node]] turns `/gnss/fix` into the shuttle's pose on the map.
