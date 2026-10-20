# ROS Workspace Design

> The rules that every package in the stack follows. How the packages are split, what goes inside one, and how parameters, topics, QoS and health checks are handled. Code: [repository root](https://github.com/Kane-Weng/NiFT-AV-shuttle)

## Functionality

A ROS 2 stack grows one node at a time. Without shared rules, each node ends up with its own way to load settings, name topics and report problems. Then nobody can tell where a value comes from or why a node is silent. This page collects the rules that the published code follows, so a new node fits in, and a reader knows where to look.

For the node graph itself, see [[System Architecture]]. To build and run the code, see [[Getting Started]].

## Design

### The repository is the workspace's `src/`

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-build-dark.svg">
  <img alt="The repository is cloned as src, then dependencies, build, test and run" src="images/diagrams/workspace-design-build-light.svg">
</picture>

The repository root holds the packages directly, with no wrapper folder. So the repository is cloned as the `src/` folder of a colcon workspace, and the [CI workflow](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/.github/workflows/ci.yml) checks it out the same way. `rosdep` installs everything that `package.xml` declares, and `pip` installs the few Python libraries that have no rosdep key. [[Getting Started]] walks through each step.

### How the packages are split

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-packages-dark.svg">
  <img alt="nift_waypoint and nift_control depend on nift_bringup, nothing depends on the others" src="images/diagrams/workspace-design-packages-light.svg">
</picture>

Each arrow is an `exec_depend` in the package's `package.xml`. `nift_sensor` depends on no other package of ours.

The packages follow the stages of the pipeline. Each one owns one stage, and its name says which. All of them start with `nift_`, so they never clash with packages from ROS or other vendors.

- **Packages talk over topics, not imports.** `nift_waypoint` never imports code from `nift_sensor`, and `nift_control` never imports code from `nift_waypoint`. They only share topics. So a package can be replaced, or fed from a bag or a simulator, without changing its neighbours.
- **The only shared code lives at the bottom.** [[nift_bringup]] holds what every stage needs, the vehicle constants now and the system launch later. Other packages depend on it, and it depends on none of them.
- **Every package is pure Python.** All four use `ament_python`, so there is no CMake to maintain.
- **No custom messages.** The published packages use standard message types only (`sensor_msgs`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `can_msgs`, `visualization_msgs`). There is no interface package to build first, and any ROS tool can read every topic.

### Anatomy of a package

Every package has the same layout. `nift_sensor` is the fullest example.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-anatomy-dark.svg">
  <img alt="The source files of nift_sensor and what colcon build installs from them" src="images/diagrams/workspace-design-anatomy-light.svg">
</picture>

The left side is what we write. The right side is what `colcon build` installs, and what `ros2 run` and `ros2 launch` find. The `console_scripts` in `setup.py` put one executable per node into `lib/nift_sensor/`. Its `data_files` copy `package.xml`, `config/` and `launch/` into `share/nift_sensor/`. The node modules go to Python's `site-packages`, and `test/` isn't installed.

| File | What it does |
|---|---|
| `package.xml` | Declares the dependencies. `rosdep` installs them, and colcon uses them to build the packages in the right order. Every package uses format 3 and the `Apache-2.0` license. |
| `setup.py` | Lists one `console_scripts` entry per node, e.g. `beacon_node = nift_sensor.beacon_node:main` ([`setup.py` L30-L36](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/setup.py#L30-L36)). Its `data_files` install `config/*.yaml` and `launch/*.launch.py` into the package's share folder ([L12-L18](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/setup.py#L12-L18)). |
| `setup.cfg`, `resource/<pkg>` | Boilerplate. They put the executables where `ros2 run` looks, and register the package in the ament index. |
| `<pkg>/<node>.py` | One module per node. The executable has the module's name, and so does the node's wiki page. Code without ROS in it, such as the geometry in `nift_waypoint/utils/`, sits in its own modules. |
| `config/*.yaml` | Parameter files, one section per node. |
| `launch/*.launch.py` | Starts one or more nodes with their parameter files. |
| `test/` | `test_flake8.py`, `test_pep257.py` and `test_copyright.py` from the ROS package template, plus unit tests where the code has rules to pin down (`nift_control/test/test_can_interface.py`). |
| `README.md` | What the package does, how it fits the pipeline, and how to run it. |
| `requirements.txt`, `.env_example` | Only where needed. `nift_sensor` has both, for its socket.io client and its Octane credentials. |

Each node module also follows the same pattern.

- **A header docstring.** It names the file, the author and the date, describes the node and ends with a `Usage` line such as `ros2 run nift_sensor beacon_node`.
- **A `main()` that exits cleanly.** It catches <kbd>Ctrl</kbd>+<kbd>C</kbd> and `ExternalShutdownException`, destroys the node and calls `rclpy.try_shutdown()` ([`beacon_node.py` L337-L358](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L337-L358)). Stopping a node prints no traceback, so a real error stands out in the log.

> [!NOTE]
> The template's copyright test is skipped in every package, because the source files have no license header yet. The flake8 and pep257 tests run and pass.

### Constants, parameters and secrets

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-settings-dark.svg">
  <img alt="A node gets constants, parameters and secrets from three places" src="images/diagrams/workspace-design-settings-light.svg">
</picture>

A node gets its settings from three places. Which one a value belongs to depends on who may change it.

| Kind | Where it lives | Who changes it | Examples |
|---|---|---|---|
| Vehicle constant | `ShuttleConfig` in [[nift_bringup]], a frozen dataclass | Nobody at runtime. Only a change to the vehicle changes it. | wheelbase, steering limit, speed limit, body size |
| Parameter | declared in the node with a default, set from `config/*.yaml` or the command line | Whoever runs the stack, for a site, a test or a tuning session | DBSCAN radius, map file, map origin, GNSS timeout, topic names |
| Secret or endpoint | environment variables, usually from a `.env` file that git ignores | Each machine | Octane API key, server URL, beacon IDs |

Constants are imported, not passed as parameters. So a node can't run with a wheelbase that differs from the other nodes', and the frozen dataclass can't be changed by accident. A node derives what it needs from them. For example, `waypoint_node` computes the shuttle's minimum turning radius from `wheel_base` and `max_steering_angle` ([`waypoint_node.py` L127-L131](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L127-L131)).

Secrets never become parameters, because parameter files are committed and anyone can read a running node's parameters. `beacon_node` reads its Octane settings from the environment, and only [`.env_example`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/.env_example) with empty values is in git.

### How a parameter reaches a node

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-params-dark.svg">
  <img alt="How a parameter file reaches shuttle_tf_node" src="images/diagrams/workspace-design-params-light.svg">
</picture>

1. The YAML file lives in the package's `config/` folder. Its top key is the node's name, and the values sit under `ros__parameters`.
2. `colcon build` installs it into the package's share folder, because `setup.py` lists `config/*.yaml` in `data_files`.
3. The launch file finds the installed copy with `get_package_share_directory` and hands it to the node ([`shuttle_tf.launch.py` L26-L36](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/launch/shuttle_tf.launch.py#L26-L36)). Without a launch file, `ros2 run ... --ros-args --params-file <file>` does the same, and `-p name:=value` sets a single value.
4. The node declares every parameter with a default, then reads it ([`shuttle_tf_node.py` L46-L54](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L46-L54)). Every parameter has a default in the code, so a node also starts with no YAML at all.

`waypoint_node` goes one step further. It reads all its parameters into a typed dataclass in one place, and clamps values that would break the planner ([`waypoint_node.py` L495-L534](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L495-L534)). It refuses to start without a map ([L96-L98](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L96-L98)). A bad setting then fails at startup, not in the middle of a drive.

> [!WARNING]
> ROS matches a YAML section to a node by the node's **name**, which can differ from the executable's name. A section with the wrong name is ignored without any message, and the node silently runs on its code defaults. `shuttle_tf.yaml` is keyed `shuttle_dynamic_broadcaster`, but the launch file names the node `shuttle_tf_broadcaster`, so the file doesn't apply. Check a running node with `ros2 param get <node> <param>`.

### Topic names

- **Absolute names.** Every published node uses names with a leading slash, such as `/gnss/fix`. The name stays the same whatever namespace a node is started in.
- **Grouped by source.** The GNSS topics share the `/gnss/` prefix. Other topics are named by what they carry, such as `/obstacles` and `/planned_path`.
- **Units in the name when the type doesn't say.** `/gnss/heading_deg` is a plain `Float64`, so its name carries the unit.
- **RViz's own names for operator input.** `/goal_pose` and `/initialpose` are the topics of RViz's "2D Goal Pose" and "2D Pose Estimate" tools, so RViz works with no extra setup.
- **Topic names as parameters where a source may change.** `lidar_node` takes `input_topic` and `obstacles_topic`, and `waypoint_node` takes `fix_topic` and `odom_topic`. A bag or a simulator can then feed the node without a remap.
- **Debug output on its own topics.** `lidar_node` publishes its intermediate clouds on `/ground_points`, `/nonground_points` and `/front_points`, and `publish_debug_clouds` turns them off.

### QoS choices

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-qos-dark.svg">
  <img alt="The QoS profile of each topic between the nodes" src="images/diagrams/workspace-design-qos-light.svg">
</picture>

Each arrow names the topic and its QoS profile from the table below. The QoS profile of a topic follows from what a lost or late message costs.

| Profile | Topics | Why |
|---|---|---|
| Sensor data (`qos_profile_sensor_data`: best effort, volatile, keep last 5) | `/gnss/fix`, `/gnss/heading_deg`, `/gnss/vel` | A new sample arrives every 20 ms. A lost one is replaced by the next, and an old one is worth nothing, so nothing is resent. Publisher and subscribers both use this profile ([`beacon_node.py` L147-L150](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/beacon_node.py#L147-L150)). |
| Latched (reliable, transient local, keep last 1) | `/planned_path` | The path is published once per goal. A subscriber that starts later, such as the controller after a restart, still gets the latest path ([`waypoint_node.py` L174-L191](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/waypoint_node.py#L174-L191)). |
| Reliable, short queue (depth 2) | `/scan` into `lidar_node` | If a scan takes longer to process than the next one takes to arrive, old scans are dropped instead of piling up ([`lidar_node.py` L213-L220](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L213-L220)). |
| Reliable, long queue (depth 50) | `/obstacles` | One scan gives one message per obstacle, all in one burst. The queue holds a whole burst. |
| Default (reliable, depth 10) | `/goal_pose`, `/initialpose`, `/force_offroad`, markers, debug clouds | Rare or human-made messages. Every one of them should arrive. |

> [!TIP]
> A best-effort subscriber accepts a reliable publisher, but not the other way round. So `ros2 topic pub /gnss/fix ...`, which publishes reliably, can feed `shuttle_tf_node` by hand. To read a latched topic, start `ros2 topic echo` before the message is sent, or give it `--qos-durability transient_local`.

### One code path for the shuttle and the simulator

The published nodes have no simulation mode. Instead, the simulator offers the same interfaces as the hardware, and only the endpoints change.

| Interface | On the shuttle | In simulation | What changes |
|---|---|---|---|
| GNSS | Octane server | Octane emulator in the CARLA bridge | the server address in the environment |
| LiDAR | LiDAR driver on `/scan` | CARLA LiDAR on `/scan` | nothing |
| CAN | `ros2_socketcan` on `/to_can_bus` | virtual ECU on `/to_can_bus` | nothing |

So every simulated run tests the same code that drives the shuttle. [[System Architecture]] shows this as a diagram. The CARLA bridge and the system launch that chooses between the two are published later.

### Health reporting

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-health-dark.svg">
  <img alt="Every node reports its health on /diagnostics" src="images/diagrams/workspace-design-health-light.svg">
</picture>

Every node creates a `diagnostic_updater.Updater`, sets a hardware ID and adds one named check ([`shuttle_tf_node.py` L78-L94](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/shuttle_tf_node.py#L78-L94)). The updater publishes the result on `/diagnostics` about once a second, so one tool shows the health of the whole stack.

| Node | Hardware ID | Check | ERROR when |
|---|---|---|---|
| `beacon_node` | `gnss_beacon` | GNSS Interface | the socket is down, or connected but the beacon data is stale |
| `shuttle_tf_node` | `tf_broadcaster` | TF Bridge | no GNSS fix for more than 2 s |
| `lidar_node` | `lidar_perception` | Obstacle Detection | no point cloud for more than 2 s |
| `waypoint_node` | `nav_stack` | Lanelet2 Router | the map is empty or failed to load |

Most checks report WARN until the first message arrives, then judge the age of the newest input.

> [!IMPORTANT]
> **Stale data is never sent as fresh.** When its input stops, a node goes silent or says so. It doesn't repeat its last output. `beacon_node` stops publishing `/gnss/*` once either beacon goes quiet, so a dead link looks like silence rather than a frozen position. `lidar_node` publishes an empty "clear" polygon for a scan with no obstacles, so a consumer never keeps an obstacle that is gone.

### Tests and CI

Every push runs the [CI workflow](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/.github/workflows/ci.yml) in the `ros:humble` container. It installs the dependencies with `rosdep` and each `requirements.txt`, builds with colcon and runs `colcon test`. The lint tests are part of the test suite, so a style error fails the build like a broken unit test.

## References

- [ROS 2 Humble: Creating a package](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html)
- [ROS 2 Humble: About Quality of Service settings](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)
- [ROS 2 Humble: Using parameters in a class](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-Python.html)
- [REP 144: ROS package naming](https://www.ros.org/reps/rep-0144.html)
- [`diagnostic_updater`](https://github.com/ros/diagnostics)
