# rosbridge

> How a web browser, or any program without ROS, can read and write ROS 2 topics and call services through JSON over a WebSocket. Used by: [[nift_web]]

## 1. Concepts

<details>
<summary><b>Why a browser can't join ROS directly</b></summary>

ROS 2 nodes talk over DDS. DDS finds other nodes with UDP multicast and sends data over UDP. A web page can't do either. A browser only opens HTTP requests and WebSockets, and only to a server it is pointed at. So a page needs a server in the middle that is a ROS node on one side and a WebSocket server on the other.

That server is rosbridge. It comes from the community project rosbridge_suite, and on ROS 2 Humble it installs with `sudo apt install ros-humble-rosbridge-server`.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/rosbridge-layers-dark.svg">
  <img alt="A browser reaches ROS 2 through roslibjs and the rosbridge server" src="images/diagrams/rosbridge-layers-light.svg">
</picture>

The browser side uses a client library, usually roslibjs for JavaScript. Other clients exist for Python (`roslibpy`), C# and Unity. Any program that speaks WebSocket and JSON can be a client, even a command line tool.

</details>

<details>
<summary><b>JSON over WebSocket</b></summary>

A WebSocket is a long-lived, two-way connection that starts as an HTTP request and then stays open. Either side can send a message at any time, so the server can push each new ROS message to the browser without being asked again.

rosbridge sends JSON text. Every message has an `op` field that says what it is, and a ROS message becomes a JSON object with the same field names. A `NavSatFix` arrives like this.

```json
{"op": "publish", "topic": "/gnss/fix",
 "msg": {"header": {"stamp": {"sec": 1792470510, "nanosec": 0}, "frame_id": "gps"},
         "latitude": 42.30051, "longitude": -83.69872, "altitude": 250.1, "...": "..."}}
```

JSON is easy to read and to debug, but it is bigger and slower than DDS's binary format. A point cloud or an image as JSON is many times larger than the raw bytes. rosbridge can compress with PNG or CBOR, and a client can ask for a `throttle_rate` so it gets at most one message per interval. For a dashboard with positions, paths and status text, plain JSON is fine.

</details>

<details>
<summary><b>The protocol operations</b></summary>

The rosbridge protocol is a short list of operations. A client sends `subscribe`, and the server sends a `publish` for every new message on that topic. To publish, a client first sends `advertise`, then a `publish` for each message. A service call is `call_service`, answered by one `service_response`.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/rosbridge-ops-dark.svg">
  <img alt="The rosbridge operations for a subscription, a publish and a service call" src="images/diagrams/rosbridge-ops-light.svg">
</picture>

The main operations are these.

| `op` | Sent by | Meaning |
|---|---|---|
| `subscribe` / `unsubscribe` | client | start or stop receiving a topic. Options: `type`, `throttle_rate`, `queue_length`, `compression` |
| `advertise` / `unadvertise` | client | create or remove a publisher in rosbridge's node |
| `publish` | both | one message on a topic |
| `call_service` | client | call a service with `args`. An `id` matches the reply |
| `service_response` | server | the reply, with `values` and `result` (true or false) |
| `advertise_service` | client | offer a service that ROS nodes can call, answered by the client |
| `fragment` | both | one piece of a message too big to send at once |
| `status` | server | errors and warnings, such as an unknown message type |

Type names can be written short (`std_srvs/Trigger`) or in the full ROS 2 form (`std_srvs/srv/Trigger`). rosbridge loads the message definition by name at runtime, so the client needs no generated code. The cost is that a typo or a wrong field name only shows up as a `status` error or a silently ignored field at runtime.

</details>

<details>
<summary><b>roslibjs</b></summary>

roslibjs wraps the protocol in a few JavaScript classes.

```js
const ros = new ROSLIB.Ros({ url: 'ws://localhost:9090' })

const fix = new ROSLIB.Topic({ ros, name: '/gnss/fix', messageType: 'sensor_msgs/NavSatFix' })
fix.subscribe(msg => console.log(msg.latitude, msg.longitude))

const stop = new ROSLIB.Service({ ros, name: '/safe_stop', serviceType: 'std_srvs/Trigger' })
stop.callService(new ROSLIB.ServiceRequest({}), res => console.log(res.success, res.message))
```

`Ros` holds the connection and emits `connection`, `error` and `close` events. It doesn't reconnect by itself, so an app that should survive a restart of the stack opens a new `Ros` after `close`. Each `Topic` and `Service` reuses the one connection.

</details>

<details>
<summary><b>Security</b></summary>

rosbridge for ROS 2 has no login. Anyone who can open the port can read every topic, publish to any topic and call any service. On a robot that includes driving commands, so treat the port like a remote control.

- **Bind address.** `address:=127.0.0.1` accepts only local connections. Remote users then reach it through an SSH tunnel, e.g. `ssh -L 9090:localhost:9090 <robot>`.
- **Network.** Keep the robot on a private network or a VPN. Never forward the port to the internet.
- **Allow lists.** The parameters `topics_glob`, `services_glob` and `params_glob` limit which names a client may use, e.g. `['/gnss/*', '/planned_path']`.
- **TLS.** With `certfile` and `keyfile`, rosbridge serves `wss://`, encrypted. A page served over HTTPS may only open `wss://`, because browsers block plain `ws://` from a secure page.
- **Message size.** `max_message_size` caps what the server accepts. Keep it as small as the largest real message.

</details>

## 2. In our stack

[[nift_web]] starts `rosbridge_websocket` with `web.launch.py`, on port 9090 and all interfaces by default. Our React dashboard uses roslibjs through a few small hooks (`useRos`, `useRosTopic`, `useRosPublisher`, `useRosService`, `useObstacles`), so components never call roslibjs directly. The app reconnects every 3 seconds after a `close`.

Every service call waits for its `service_response`. A reply with `result` false, or no reply within 5 seconds, counts as a failed call, and the dashboard shows the reply either way. `/obstacles` is never throttled, because one LiDAR frame arrives as several messages and a `throttle_rate` would drop some of them.

We made three choices. The launch file raises `max_message_size` to 10 MB, because the Lanelet2 map arrives as one large `MarkerArray`. The dashboard subscribes without compression, since every other message it reads is small. And we keep the bridge on the shuttle's private network without allow lists for now, because the dashboard needs both the controller's services and `/teleop_cmd_vel`.

## 3. References

- [rosbridge_suite](https://github.com/RobotWebTools/rosbridge_suite), the server, and its [protocol specification](https://github.com/RobotWebTools/rosbridge_suite/blob/ros2/ROSBRIDGE_PROTOCOL.md).
- [roslibjs](https://github.com/RobotWebTools/roslibjs), the JavaScript client.
- [roslibpy](https://github.com/gramaziokohler/roslibpy), a Python client for the same protocol.
- [The WebSocket protocol, RFC 6455](https://datatracker.ietf.org/doc/html/rfc6455).
- [Foxglove bridge](https://github.com/foxglove/ros-foxglove-bridge), a faster binary alternative used by Foxglove Studio.
