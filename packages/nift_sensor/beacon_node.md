# beacon_node

> Reads the shuttle's front and rear RTK GNSS beacons from Mcity's Octane server, checks the feed, and publishes position, heading and speed. Package: [[nift_sensor]]. Code: [`nift_sensor/beacon_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/beacon_node.py), feed checks in [`gnss_hygiene.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/gnss_hygiene.py), Octane helpers in [`octane_client.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/octane_client.py)

## 1. Functionality

The shuttle needs its global position, its heading and its speed, both to plan a route toward a goal and to follow it. It carries two GNSS beacons, one at the front and one at the rear, and Mcity's Octane server reports their positions. `beacon_node` turns those reports into ROS 2 topics for [[shuttle_tf_node]], [[localization_node]], [[waypoint_node]] and [[trajectory_controller]].

The node also guards against quiet failures. The Octane feed repeats positions, delivers some late, and sometimes relays an old position under a fresh timestamp. The node checks every delivery. If the feed stops or stops making sense, it publishes nothing instead of a frozen or wrong position, and downstream nodes see silence, which they can detect.

GNSS, RTK, the two-antenna heading and socket.io are explained in [[GNSS RTK]]. This page covers how the node uses them.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-interfaces-dark.svg">
  <img alt="beacon_node reads Octane and publishes position, heading and speed" src="images/diagrams/beacon_node-interfaces-light.svg">
</picture>

The main outputs are the accepted front and rear pair, as position, heading and speed. Two more topics show the raw feed, for [[localization_node]] and for recording bags.

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/gnss/fix` | `lat 42.30051, lon −83.69872` | the front antenna is here | `sensor_msgs/NavSatFix` |
| `/gnss/heading_deg` | `92.0` | the shuttle faces just south of east | `std_msgs/Float64` |
| `/gnss/vel` | `twist.linear.x 2.0` | the front antenna moves at 2 m/s | `geometry_msgs/TwistStamped` |
| `/gnss/raw/rear` | `lat 42.30051, lon −83.69875`, status NO_FIX | a rear delivery the checks dropped | `sensor_msgs/NavSatFix` |
| `/gnss/hygiene` | `{"antenna": "rear", "verdict": "older_position", …}` | why that delivery was dropped | `std_msgs/String` |

<details>
<summary>All inputs and outputs, with types and rates</summary>

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | Octane `/octane` namespace | socket.io events | as Octane sends them | `beacon_update` and `v2x_BSM` for every tracked beacon |
| out | `/gnss/fix` | `sensor_msgs/NavSatFix` | 50 Hz while fresh | Position of the **front** antenna of the accepted pair, in frame `gps` |
| out | `/gnss/heading_deg` | `std_msgs/Float64` | 50 Hz while fresh | Compass heading of the rear to front vector, 0° = north, clockwise |
| out | `/gnss/vel` | `geometry_msgs/TwistStamped` | 50 Hz while fresh | Front antenna speed in m/s in `twist.linear.x` |
| out | `/gnss/raw/front`, `/gnss/raw/rear` | `sensor_msgs/NavSatFix` | every delivery | Stamped with Octane's `updated` time. Status FIX if the delivery is in the published stream, NO_FIX if a check dropped it |
| out | `/gnss/hygiene` | `std_msgs/String` (JSON) | per dropped delivery | `antenna`, `verdict`, `updated`, `lat`, `lon`. Also re-anchors, and `no_pair` positions |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Health under the name `GNSS Interface`, with a count per check |

</details>

All `/gnss/*` topics except `/gnss/hygiene` use the best effort sensor data QoS profile, so a subscriber needs a compatible profile.

## 3. Design

The node has two halves that share one state. The socket.io client runs in its own thread and passes each delivery to the feed checks, which keep the accepted pair. A 50 Hz ROS timer reads that pair and publishes. A lock keeps the two from touching the state at the same time.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-threads-dark.svg">
  <img alt="Two threads share the latest beacon records under a lock" src="images/diagrams/beacon_node-threads-light.svg">
</picture>

### 3.1 Connecting to Octane

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-octane-dark.svg">
  <img alt="Connecting, authenticating and reconnecting to Octane" src="images/diagrams/beacon_node-octane-light.svg">
</picture>

At startup the node reads its settings with `octane_config()` from `octane_client.py`. Variables already in the environment win over the `.env` file. Then it connects with a `socketio.Client`. The `connect` handler sends `auth` with the API key. The `auth_ok` handler joins the two data channels. Two more handlers pass every `beacon_update` and `v2x_BSM` event to `_handle_payload`.

When the connection drops, the client reconnects with no limit, and each reconnect authenticates and joins again through the same handlers.

### 3.2 Checking the feed

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-checks-dark.svg">
  <img alt="Each event is normalized, filtered by beacon ID and checked before it can join the accepted pair" src="images/diagrams/beacon_node-checks-light.svg">
</picture>

Octane sends updates for every tracked beacon, in two formats. `normalize()` in `octane_client.py` converts both into one record with an ID, a timestamp, latitude, longitude, elevation, speed and heading. Octane reports speed in knots, which we measured on the shuttle, so `normalize()` converts it to m/s. The node keeps only the two beacon IDs from its configuration.

Each delivery then goes through the feed checks in `BeaconHygiene` ([`gnss_hygiene.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/gnss_hygiene.py)). They were tuned on shuttle bags, where about 40 % of the deliveries repeat a position (Octane relays 15 times a second, the receivers make 10 positions).

- **Per antenna.** A stamp older than the newest is dropped as late. A repeated position keeps the antenna fresh but adds nothing new. While moving, a position that stays frozen for too long is a stuck feed, and a position that falls behind the antenna's own track is an older epoch sent late. A jump in Octane's clock is followed, not rejected.
- **Per pair.** Each new position is paired with the other antenna's latest one. The pair must have the right length between the antennas, a heading close to the last accepted pair's, and a midpoint where the speed and heading put it.

A pair that passes becomes the accepted pair, which the timer publishes. A pair that fails is dropped, and the last accepted pair keeps ageing. If nothing passes for `reset_s` (2 s), the next consistent pair is accepted without the heading and step checks. This re-anchor means a long outage or a lasting offset can never lock the feed out forever.

Every delivery also goes out on `/gnss/raw/front` or `/gnss/raw/rear`, with status FIX or NO_FIX, and every dropped one on `/gnss/hygiene` with its verdict. [[localization_node]] uses both.

> [!IMPORTANT]
> **The antenna distance is learned at start-up.** The checks learn how far apart the antennas are and accept nothing before that. At rest it takes about a second. While driving it takes 2 to 8 s, and the distance is learned again at the next stop. Diagnostics show `antenna baseline (m): learning` until it is done.

<details>
<summary><b>How the distance is learned while driving</b></summary>

The checks take the median of the latest 20 learning pairs once 3/4 of them agree within 5 cm. At rest every pair counts. While driving, a pair counts only if its two stamps are so close that the speed moves an antenna at most 5 cm between them. Such a pair comes from one receiver epoch, while a pair an epoch apart would make the distance too long or too short. Old positions from a backlog after a gap carry fresh stamps, so they can look close, but they disagree with the rest and the 3/4 rule keeps them out. In the sim's model of the real feed, a start while driving learns the distance within 1 cm, after 2 to 8 s (longer near top speed).

If one antenna lagged through the whole learning, every moving pair would be off by the same amount, and the 3/4 rule could not tell. So a distance learned while driving is learned again the next time the shuttle stands still, and diagnostics show `antenna baseline learned: while moving` until then. Until October 2026 the node learned only at rest, so a restart while driving published nothing until the next stop.

</details>

### 3.3 Publishing

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-publish-dark.svg">
  <img alt="Each 20 ms tick publishes only when both beacons are fresh" src="images/diagrams/beacon_node-publish-light.svg">
</picture>

On each 20 ms tick, the timer publishes the accepted pair (`_publish_latest` and `_publish_gnss`).

- `/gnss/fix` is the front antenna's position. Its timestamp is Octane's `updated` time for the front beacon. If that can't be parsed, the node uses its own clock.
- Octane doesn't report the RTK solution type, so every fix is marked `STATUS_FIX`, with unknown covariance.
- `/gnss/heading_deg` comes from `compute_heading_from_beacons`. It converts both positions to metres east and north with the WGS-84 radii at their mean latitude, then takes the bearing of the rear to front vector. The heading Octane reports per beacon is not used.
- `/gnss/vel` is published only when the update includes a speed. It is unsigned.

`/gnss/fix` is the antenna's position, not the shuttle's centre. [[shuttle_tf_node]] and [[localization_node]] move it back to `base_link`.

### 3.4 The stale gate

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-stale-gate-dark.svg">
  <img alt="The stale gate: waiting, fresh and stale" src="images/diagrams/beacon_node-stale-gate-light.svg">
</picture>

If the feed stops, the timer would keep republishing the last pair at 50 Hz, and a frozen position would look exactly like a healthy one. The stale gate prevents that. When either antenna has gone `gnss_timeout_s` (0.5 s) without a new position, or no pair has passed the checks for that long, the node stops publishing `/gnss/fix`, `/gnss/heading_deg` and `/gnss/vel`. It starts again once a fresh pair is accepted. The raw topics keep flowing.

> [!WARNING]
> An Octane outage or a feed that fails the checks shows up as **silence** on `/gnss/*`, never as a frozen position. Every consumer must treat a missing message as "position unknown". The trajectory controller brings the shuttle to a safe stop when `/gnss/vel` stays silent while driving.

### 3.5 Simulation

The node has no simulation mode. In CARLA an emulator speaks Octane's protocol, and the launch in [[nift_bringup]] points the `MCITY_OCTANE_*` variables at it, so the node runs unchanged.

## 4. Configuration

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-config-dark.svg">
  <img alt="Where each setting acts on the pipeline" src="images/diagrams/beacon_node-config-light.svg">
</picture>

The connection settings come from environment variables, which act on the connection and the ID filter. They usually come from a `.env` file, which `octane_client.find_env_file()` finds by searching upward from the source file. [`.env_example`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/.env_example) lists every variable with an empty value. The ROS parameters act on the feed checks and the stale gate. [`config/beacon_node.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/beacon_node.yaml) holds them, with the code defaults, so they are easy to find. The launch sets `hygiene.enabled` from its `gnss_checks` argument.

<details>
<summary>All settings, with defaults</summary>

| Group | Name | Default | Meaning |
|---|---|---|---|
| Connection (env) | `MCITY_OCTANE_KEY` | none | API key for Octane. The node refuses to start without it |
| | `MCITY_OCTANE_SERVER` | `https://octane.invalid` | Octane server URL. The default is a placeholder that never resolves |
| | `MCITY_OCTANE_NAMESPACE` | `/octane` | socket.io namespace |
| Filter (env) | `MCITY_FRONT_BEACON_ID` | empty | ID of the front beacon |
| | `MCITY_REAR_BEACON_ID` | empty | ID of the rear beacon |
| Stale gate | `gnss_timeout_s` | 0.5 s | Stop publishing once an antenna's last new position, or the last accepted pair, is this old |
| Feed checks | `hygiene.enabled` | true | false publishes every new stamp, with no checks |
| Per antenna | `hygiene.stuck_speed_mps` | 0.3 m/s | At or above this reported speed the antenna counts as moving |
| | `hygiene.stuck_s` | 0.3 s | Moving, the same position first stamped longer ago is a stuck feed |
| | `hygiene.time_jump_s` | 0.3 s | Stamp interval and arrival interval differing by more is a clock jump |
| | `hygiene.order_tol_m` | 0.05 m | Moving, a position this far behind the antenna's own track is an older epoch |
| Per pair | `hygiene.antenna_baseline_m` | 0 | Front to rear distance. 0 learns it at start-up |
| | `hygiene.baseline_learn_pairs` | 20 | Pairs used to learn it, 3/4 of which must agree within 5 cm |
| | `hygiene.baseline_tol_m` | 0.15 m | Allowed error of the pair length, plus what the speed explains |
| | `hygiene.heading_tol_deg` | 5° | Allowed heading change from the last accepted pair, plus what the distance driven allows |
| | `hygiene.step_tol_m` | 0.3 m | Allowed midpoint jump across the direction of travel |
| | `hygiene.along_tol_m` | 0.5 m | Allowed midpoint jump along it |
| | `hygiene.reset_s` | 2.0 s | With no accepted pair this long, re-anchor on the next consistent one. Keep it at least 0.3 s above [[localization_node]]'s `filter.bridge_s` |
| | `hygiene.pair_window_s` | 0.5 s | Front and rear stamps at most this far apart to form a pair |
| | `hygiene.sync_s` | 0.15 s | And this close for the pair to become the reference |

</details>

> [!IMPORTANT]
> Never commit a filled-in `.env`. Copy `.env_example` to `.env` and put the real values there. Git ignores `.env`.

## 5. Failure modes and health

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/beacon_node-health-dark.svg">
  <img alt="Diagnostics states of the GNSS interface" src="images/diagrams/beacon_node-health-light.svg">
</picture>

The node reports its health through ROS diagnostics under the name `GNSS Interface`, with hardware ID `gnss_beacon`. Besides the state, it reports the learned antenna distance and a count for each check (`feed check accepted`, `feed check stuck`, and so on). When something goes wrong, the node never guesses. It drops the bad delivery, and if no good pair remains, it goes silent.

<details>
<summary>Failure cases</summary>

| Problem | What the node does | What you see |
|---|---|---|
| `MCITY_OCTANE_KEY` missing | Raises at startup | The node exits with `MCITY_OCTANE_KEY not set` |
| Server unreachable at startup | The first `connect` fails | The node exits with a connection error. Automatic reconnection only covers a connection that drops later |
| Connection drops while running | Reconnects with no limit, then authenticates and joins again | Diagnostics ERROR `DISCONNECTED`, then the stale gate closes until data flows again |
| Octane stops sending new positions | Stale gate closes after `gnss_timeout_s` | `/gnss/*` silent, one warning, diagnostics ERROR `STALE` |
| Late, stuck or older positions | Dropped by the checks | `/gnss/hygiene` names the verdict, the counts in diagnostics rise |
| Antennas swapped, or one jumps | The pair fails the checks, the gate closes | Silence until the re-anchor after `reset_s` |
| Started while moving | Learns the antenna distance from pairs of one epoch, then again at the next stop | `/gnss/*` silent for a few seconds, diagnostics show `learning` |
| Update without a speed | Skips `/gnss/vel` for that tick | `/gnss/fix` and `/gnss/heading_deg` continue |

</details>

> [!CAUTION]
> The stale gate only arms once the first pair is accepted. If authentication is refused or a beacon ID is wrong, no data ever matches, `/gnss/*` stays silent and diagnostics still say `Connected to RTK Server`. When `/gnss/fix` is silent at startup, check the API key and both IDs first.

On <kbd>Ctrl</kbd>+<kbd>C</kbd> the node disconnects the socket before it shuts down.

## 6. Running and testing

The system launch in [[nift_bringup]] starts the node as `beacon_node` with `config/beacon_node.yaml`. On its own it runs under the name `nift_beacon_node`. The YAML file is keyed `/**`, so it applies under either name.

```bash
cp nift_sensor/.env_example nift_sensor/.env     # then fill in the values
ros2 run nift_sensor beacon_node --ros-args --params-file nift_sensor/config/beacon_node.yaml
ros2 run nift_sensor beacon_node --ros-args -p hygiene.enabled:=false
ros2 topic hz /gnss/fix                           # about 50 Hz while data is fresh
ros2 topic echo /gnss/hygiene                     # every dropped delivery and why
```

The node logs `socket connected, sending auth`, then `auth_ok, joining channels beacon + v2x_obu_parsed` when the handshake works. To record the raw feed without ROS, for example to map where GNSS drops out, use [[octane_logger]].

<details>
<summary>Tests that cover this node</summary>

| Test | Covers |
|---|---|
| `test_gnss_hygiene.py` | The feed checks on synthetic feeds shaped like the shuttle bags: clean drives and full-lock turns, reversing, older epochs, stuck feeds, out-of-order stamps, swaps, one-antenna jumps, RTK float scatter, re-anchoring, clock steps and late bursts, the antenna distance learned while driving (also with a backlog or one antenna lagging), and `filter.bridge_s` against `reset_s` |
| `test_octane_client.py` | `normalize()` on both payload formats, and the knots to m/s conversion |
| `test_shuttle_tf_heading.py` | The heading from `compute_heading_from_beacons`, fed through [[shuttle_tf_node]], gives the pose back |

</details>

## 7. Background

- [[GNSS RTK]] covers GNSS, RTK corrections, the two-antenna heading, WGS-84, Octane and socket.io.
- [[Coordinate Frames and TF2]] explains how [[shuttle_tf_node]] turns `/gnss/fix` into the shuttle's pose on the map.
- [[Localization Filter]] explains how [[localization_node]] uses the raw feed.
