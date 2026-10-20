# octane_logger

> Records the raw Octane beacon feed and the network link to a file, without ROS, for mapping where GNSS drops out and for studying the feed. Package: [[nift_sensor]]. Code: [`nift_sensor/octane_logger.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/octane_logger.py)

## 1. Functionality

The shuttle's position comes from Mcity's Octane server, which relays the two GNSS beacons over the network (see [[GNSS RTK]]). On parts of the track the feed pauses. A pause can have two causes. The beacons' own uplink may lose coverage, or the computer on the shuttle may lose its Wi-Fi link to the server. [[beacon_node]] only sees that positions stop, and it goes silent.

`octane_logger` answers the questions behind those pauses. It logs every event Octane sends, exactly as it arrives, and next to it a probe of the network link once a second. Driving a lap with the logger running gives a record of where the feed paused and whether the link was down at the same time. The raw log also shows fields that `beacon_node` doesn't use.

The logger is a plain Python program, not a ROS node. It runs next to the stack or on its own, for example during a manual drive with nothing else running. It uses the same server, key and beacon IDs as `beacon_node`.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/octane_logger-interfaces-dark.svg">
  <img alt="octane_logger records the Octane feed and the network link to files" src="images/diagrams/octane_logger-interfaces-light.svg">
</picture>

| Input or output | Example | Reads as |
|---|---|---|
| Octane event | `beacon_update`, front beacon, `updated 21:28:06.080` | a delivery of the front antenna |
| JSONL line | `{"t": …, "mono": …, "ev": "beacon_update", "data": {…}}` | that delivery, with the wall and monotonic receive times |
| JSONL line | `{"ev": "net", "data": {"rtt_ms": 38.2, "wifi": {"wlan0": {"level_dbm": -54.0}}}}` | the server answered a TCP connect in 38 ms, Wi-Fi at −54 dBm |
| Status line | `<front ID>: 152 msgs, 98 new, longest wait 0.21 s` | in the last 10 s the front antenna sent 98 new positions, never waiting more than 0.21 s |

<details>
<summary>All inputs and outputs</summary>

| Direction | Name | Meaning |
|---|---|---|
| in | `MCITY_OCTANE_*` | Server, namespace, key and beacon IDs, from the environment or `nift_sensor/.env`, read by `octane_client.octane_config()` |
| in | Octane `/octane` namespace | Every socket.io event the server sends, through a catch-all handler |
| in | `/proc/net/wireless` | Link quality and signal level of each Wi-Fi interface |
| out | `<out>/octane_<YYYYmmdd_HHMMSS>.jsonl` | One JSON object per line, flushed per line: `t` wall time, `mono` monotonic time, `ev` event name, `data` payload |
| out | `<file>.summary.json` | At the end: per antenna messages, new positions, longest wait and every gap over 0.5 s, other beacons' message count, every payload key seen |
| out | standard output | A status line every `--status-period` seconds and the summary at the end |

</details>

The `ev` field is `connect`, `auth_ok`, `disconnect`, `join`, `beacon_update`, `v2x_BSM`, `net` or `note`, or any other event name the server sends.

## 3. Design

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/octane_logger-run-dark.svg">
  <img alt="One run: connect with retries, log every event and probe, write a summary at the end" src="images/diagrams/octane_logger-run-light.svg">
</picture>

`OctaneLogger.run()` opens one socket.io connection. The first connection is retried every 2 seconds, because the server may be out of reach where the drive starts. After that the client's own reconnection takes over. On `connect` the logger sends `auth` with the key, and on `auth_ok` it joins the same two channels as `beacon_node`. A catch-all handler passes every event to `on_event`, which writes it as one line.

Three threads write to the same file under a lock.

- **The socket.io thread** handles the events. Beacon payloads go through the `Tracker` first, which uses `normalize()` from `octane_client.py` to count each antenna's messages and new positions. A position is new when its `updated` stamp changes, the same rule as `beacon_node`'s stale gate. The tracker also records the longest wait between new positions and every wait over 0.5 s as a gap.
- **The network probe thread** runs every `--net-period` seconds. It times a TCP connect to the Octane host and reads the Wi-Fi level, and writes one `net` line.
- **The status thread** prints one line every `--status-period` seconds, with each antenna's counts and longest wait since the last line, the socket state, the TCP time and the Wi-Fi level.

Only the two configured beacon IDs are logged, unless `--all` is given. The account may see other vehicles' beacons, and those are only counted. When the run ends, the logger disconnects, writes the summary next to the log, and prints it.

> [!TIP]
> A gap in the beacon positions while `net` lines show a good TCP time and a strong Wi-Fi signal points at the beacons' uplink. A gap with failed TCP connects points at the shuttle's own link.

## 4. Configuration

The connection settings are the same environment variables as for [[beacon_node]], read by the same code. Everything else is a command line option.

<details>
<summary>All settings, with defaults</summary>

| Group | Name | Default | Meaning |
|---|---|---|---|
| Connection (env) | `MCITY_OCTANE_KEY` | none | API key. The logger exits without it |
| | `MCITY_OCTANE_SERVER` | `https://octane.invalid` | Server URL. The default is a placeholder that never resolves |
| | `MCITY_OCTANE_NAMESPACE` | `/octane` | socket.io namespace |
| | `MCITY_FRONT_BEACON_ID`, `MCITY_REAR_BEACON_ID` | empty | The two beacons to log. The logger exits without them |
| Output | `--out` | `octane_logs` | Output folder, relative to the current directory. Created if missing |
| Run | `--minutes` | until <kbd>Ctrl</kbd>+<kbd>C</kbd> | Stop after this long |
| | `--all` | off | Also log beacons other than the two configured ones |
| Probes | `--net-period` | 1.0 s | Period of the network probe |
| | `--status-period` | 10.0 s | Period of the status line |

</details>

## 5. Failure modes and health

The logger keeps running through every network problem, because recording those problems is its job. It never stops on its own, except at startup when settings are missing.

<details>
<summary>Failure cases</summary>

| Problem | What the logger does | What you see |
|---|---|---|
| Key or a beacon ID missing | Exits at startup | `octane_logger: … not set`, with the `.env` file it found |
| Server out of reach at startup | Retries every 2 s | `cannot connect yet`, and a `note` line with the error |
| Connection drops later | The client reconnects on its own | `disconnect` and `connect` lines. Status lines say `NOT connected` |
| No Wi-Fi interface | Logs an empty Wi-Fi map | `no Wi-Fi` in the status line |
| Server unreachable over TCP | Logs the error instead of a time | `down (…)` in the status line |

</details>

## 6. Running and testing

```bash
ros2 run nift_sensor octane_logger --out octane_logs
python3 -m nift_sensor.octane_logger --minutes 2 --all     # without sourcing ROS
```

The logger prints the server and the log file it writes, then a status line every 10 seconds. Stop it with <kbd>Ctrl</kbd>+<kbd>C</kbd>, or let `--minutes` end it. Each line of the log is JSON, so a short script or `jq` can plot the gaps against the `net` lines.

`test_octane_logger.py` covers the parts without a network. It parses a sample of `/proc/net/wireless`, and it feeds the tracker payloads to check its counts of new positions, waits, gaps, other beacons and payload keys. An end-to-end run against the simulator's Octane emulator is in `nift_carla`'s tests.

## 7. Background

- [[GNSS RTK]] covers GNSS, RTK, Octane and socket.io.
- [[beacon_node]] uses the same connection and turns the feed into ROS topics.
