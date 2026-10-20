# ROS Workspace Design

> The rules that every package in the stack follows. How the packages are split, what goes inside one, how the stack is launched, and how parameters, topics, QoS and health checks are handled. Code: [repository root](https://github.com/Kane-Weng/NiFT-AV-shuttle)

## 1. Functionality

A ROS 2 stack grows one node at a time. Without shared rules, each node loads settings, names topics and reports problems its own way. This page collects the rules our code follows, so a new node fits in and a reader knows where to look.

For the node graph itself, see [[System Architecture]]. To build and run the code, see [[Getting Started]].

## 2. Design

### 2.1 The repository is the workspace's `src/`

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-build-dark.svg">
  <img alt="The repository is cloned as src, then dependencies, build, test and run" src="images/diagrams/workspace-design-build-light.svg">
</picture>

The repository root holds the packages directly, plus a `nift_simulation/` folder with three more, which colcon finds as well. So the repository is cloned as the `src/` folder of a colcon workspace, and the [CI workflow](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/.github/workflows/ci.yml) checks it out the same way. `rosdep` installs everything that `package.xml` declares, and `pip` installs the few Python libraries that have no rosdep key. [[Getting Started]] walks through each step.

`nift_web_frontend` sits in the repository too, but it is a browser app, not a ROS package. A `COLCON_IGNORE` file keeps colcon out of it, and `npm` builds it.

### 2.2 How the packages are split

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-packages-dark.svg">
  <img alt="The packages in four layers: each depends only on layers to its left" src="images/diagrams/workspace-design-packages-light.svg">
</picture>

<sub>Each package's `package.xml` names only packages in the layers to its left (`exec_depend`).</sub>

Each package owns one job of the stack. All names start with `nift_` or `shuttle_`, so they never clash with packages from ROS or other vendors.

- **Shared facts live at the bottom.** [[nift_common]] holds the vehicle's size and limits, the sensor mounts, the CAN protocol and the map origin. It depends on no other package of ours, so every package can use it. The old `nift_bringup/shuttle_config.py` is now a two-line shim that re-exports `ShuttleConfig` from there.
- **Packages talk over topics, not imports.** Apart from `nift_common`, the autonomy packages share only topics. So a package can be replaced, or fed from a bag or a simulator, without changing its neighbours.
- **The launch sits on top.** [[nift_bringup]] starts nodes from every package, so it depends on them, and none of them depends on it. [[nift_carla]] sits above it, because its tools reuse the launch's profiles.
- **Python where we can.** Six packages use `ament_python`. [[nift_rviz_plugins]] is C++, because RViz panels are C++ plugins. [[shuttle_description]] and [[nift_web]] use `ament_cmake` only to install their files, and hold no code.
- **No custom messages.** The packages use standard message types only. There is no interface package to build first, and any ROS tool can read every topic.

### 2.3 Anatomy of a package

Every Python package has the same layout. `nift_sensor` is the fullest example.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-anatomy-dark.svg">
  <img alt="The source files of nift_sensor and what colcon build installs from them" src="images/diagrams/workspace-design-anatomy-light.svg">
</picture>

The left side is what we write. The right side is what `colcon build` installs, and what `ros2 run` and `ros2 launch` find. The `console_scripts` in `setup.py` put one executable per node into `lib/nift_sensor/`. Its `data_files` copy `package.xml` and `config/` into `share/nift_sensor/`. The node modules go to Python's `site-packages`. `requirements.txt` and `test/` aren't installed.

<details>
<summary>What each file holds</summary>

| File | What it does |
|---|---|
| `package.xml` | Declares the dependencies. `rosdep` installs them, and colcon uses them to build the packages in the right order. Every package uses format 3 and the `Apache-2.0` license. |
| `setup.py` | Lists one `console_scripts` entry per node, e.g. `beacon_node = nift_sensor.beacon_node:main`. Its `data_files` install `config/*.yaml` and `launch/*.launch.py` into the package's share folder ([`setup.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/setup.py)). |
| `setup.cfg`, `resource/<pkg>` | Boilerplate. They put the executables where `ros2 run` looks, and register the package in the ament index. |
| `<pkg>/<node>.py` | One module per node. The executable has the module's name, and so does the node's wiki page. Code without ROS in it, such as the feed checks in `gnss_hygiene.py` or the filter in `localization_filter.py`, sits in its own modules, so its tests run fast. |
| `config/*.yaml` | Parameter files, one section per node. |
| `launch/*.launch.py` | Only where a package can run on its own, e.g. `nift_carla`'s simulators and `nift_web`'s rosbridge. The stack itself starts from `nift_bringup`. |
| `test/` | `test_flake8.py`, `test_pep257.py` and `test_copyright.py` from the ROS package template, plus unit tests where the code has rules to pin down. |
| `README.md` | What the package does, how it fits the pipeline, and how to run it. |
| `requirements.txt`, `.env_example` | Only where needed. `nift_sensor` has both, for its socket.io client and its GNSS server credentials. |

</details>

<details>
<summary>The pattern every node module follows</summary>

- **A header docstring.** It names the file, the author and the date, describes the node and ends with a `Usage` line such as `ros2 run nift_sensor beacon_node`.
- **A `main()` that exits cleanly.** It catches <kbd>Ctrl</kbd>+<kbd>C</kbd> and `ExternalShutdownException`, destroys the node and calls `rclpy.try_shutdown()` (see `main()` in [`beacon_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/beacon_node.py)). Stopping a node prints no traceback, so a real error stands out in the log.

</details>

> [!NOTE]
> The template's copyright test is skipped in every package, because the source files have no license header yet. The flake8 and pep257 tests run and pass.

### 2.4 Constants, parameters and secrets

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-settings-dark.svg">
  <img alt="A node gets constants, parameters and secrets from three places" src="images/diagrams/workspace-design-settings-light.svg">
</picture>

A node gets its settings from three places. Which one a value belongs to depends on who may change it.

| Kind | Where it lives | Who changes it | Examples |
|---|---|---|---|
| Vehicle constant | `vehicle.yaml` in [[nift_common]], read through the frozen dataclass `ShuttleConfig` | Nobody at runtime. Only a change to the vehicle changes it. | wheelbase, steering limit, speed limit, antenna mounts |
| Parameter | declared in the node with a default, set from `config/*.yaml`, the launch or the command line | Whoever runs the stack, for a site, a test or a tuning session | DBSCAN radius, map file, map origin, GNSS timeout, controller gains |
| Secret or endpoint | environment variables, usually from a `.env` file that git ignores | Each machine | GNSS server key, server URL, beacon IDs |

Constants are imported, not passed as parameters. So no node can run with a wheelbase that differs from the others'. A node derives what it needs from them, e.g. `waypoint_node` takes the minimum turning radius from `ShuttleConfig`. The URDF loads the same `vehicle.yaml` through xacro.

Secrets never become parameters, because parameter files are committed and anyone can read a running node's parameters. `beacon_node` reads its GNSS server settings from the environment, and only [`.env_example`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/.env_example) with empty values is in git. In simulation the launch sets these variables to the emulator's values, so a simulated run can't reach the real server.

### 2.5 Launch: profiles and components

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-launch-dark.svg">
  <img alt="A profile becomes a plan, the plan is checked, then each component starts its nodes" src="images/diagrams/workspace-design-launch-light.svg">
</picture>

The stack starts from one launch file, `system.launch.py` in [[nift_bringup]]. It doesn't list nodes. It is assembled from **components**, one Python module each under [`components/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_bringup/nift_bringup/components). A component has three methods: `actions()` returns the nodes it starts, `check()` tests what it needs before launch, and `outputs()` names the topics only it may publish. Keeping all three in one file means a new component can't be added without saying how to check it.

A **profile** in `profiles.yaml` names the components of one kind of run, and `name:=value` switches any of them per run. Rules in `profiles.py` reject a plan that can't work, such as a planner with no pose. Then every component's check runs, and the launch only starts when none fails. [[launcher]] explains the profiles, the rules and the checks.

### 2.6 How a parameter reaches a node

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-params-dark.svg">
  <img alt="How a parameter file and launch overrides reach shuttle_tf_node" src="images/diagrams/workspace-design-params-light.svg">
</picture>

The YAML file's top key is the node's name, with the values under `ros__parameters`. `colcon build` installs it into the package's share folder. The component finds the installed copy and hands it to the node, followed by the values that must agree across the stack, such as the map origin from [[nift_common]] ([`localization.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/components/localization.py)). A later entry overrides an earlier one. Without the launch, `--ros-args --params-file <file>` does the same, and `-p name:=value` sets one value. The node declares every parameter with a default, so it also starts with no YAML at all.

`waypoint_node` also clamps values that would break the planner and refuses to start without a map. A bad setting then fails at startup, not in the middle of a drive.

> [!WARNING]
> ROS matches a YAML section to a node by the node's **name**, which can differ from the executable's name. A section with the wrong name is ignored silently, and the node runs on its code defaults. `shuttle_tf.yaml` is keyed `shuttle_dynamic_broadcaster`, so the launch starts `shuttle_tf_node` under that name. Check a running node with `ros2 param get <node> <param>`.

### 2.7 Topic names

Topic names follow five rules, so a reader can guess what a topic carries and a source can change without a remap.

<details>
<summary>The five naming rules</summary>

- **Absolute names.** Names have a leading slash, such as `/gnss/fix`, so they don't change with the namespace. GNSS topics share the `/gnss/` prefix, and the filter's topics the `/localization/` prefix.
- **Units in the name when the type doesn't say.** `/gnss/heading_deg` is a plain `Float64`, so its name carries the unit.
- **RViz's own names for operator input.** `/goal_pose` and `/initialpose` come from RViz's tools, so RViz works with no extra setup.
- **Topic names as parameters where a source may change.** For example `lidar_node` takes `input_topic`. A bag or a simulator can then feed the node without a remap.
- **Raw and debug output on their own topics.** `beacon_node` publishes the raw feed on `/gnss/raw/*` next to the checked one, and `lidar_node` its intermediate clouds, which a parameter turns off.

</details>

### 2.8 QoS choices

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-qos-dark.svg">
  <img alt="The QoS profile of each topic between the nodes" src="images/diagrams/workspace-design-qos-light.svg">
</picture>

The QoS profile of a topic follows from what a lost or late message costs.

<details>
<summary>The five QoS profiles, their topics and why</summary>

| Profile | Topics | Why |
|---|---|---|
| Sensor data (`qos_profile_sensor_data`: best effort, volatile, keep last 5) | `/gnss/fix`, `/gnss/heading_deg`, `/gnss/vel`, `/gnss/raw/*` | A lost sample is replaced by the next one 20 ms later, so nothing is resent. |
| Latched (reliable, transient local, keep last 1) | `/planned_path` | Published once per goal. A subscriber that starts later still gets the latest path. |
| Reliable, short queue (depth 2) | `/scan` into `lidar_node` | Old scans are dropped instead of piling up when processing is slow. |
| Reliable, long queue (depth 50) | `/obstacles`, `/to_can_bus` into `localization_node` | A burst of messages arrives at once. The queue holds a whole burst. |
| Default (reliable, depth 10) | `/goal_pose`, `/initialpose`, `/localization/*`, `/nav_telemetry`, markers | Rare or human-made messages, or small ones. Every one of them should arrive. |

</details>

> [!TIP]
> A best-effort subscriber accepts a reliable publisher, but not the other way round. So `ros2 topic pub /gnss/fix ...`, which publishes reliably, can feed `shuttle_tf_node` by hand. To read a latched topic, start `ros2 topic echo` before the message is sent, or give it `--qos-durability transient_local`.

### 2.9 One code path for the shuttle and the simulator

No node in the stack has a simulation branch. The simulators offer the same interfaces as the hardware: the GNSS server protocol, the `/scan` cloud and the CAN frames on `/to_can_bus`. Only launch settings change, such as the GNSS server address and `use_sim_time`. So every simulated run tests the code that drives the shuttle. [[System Architecture]] shows this as a diagram.

### 2.10 Health reporting

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/workspace-design-health-dark.svg">
  <img alt="Every node reports its health on /diagnostics" src="images/diagrams/workspace-design-health-light.svg">
</picture>

Every node creates a `diagnostic_updater.Updater`, sets a hardware ID and adds one named check. The updater publishes the result on `/diagnostics` about once a second, so one tool shows the health of the whole stack. The System Health panel in RViz and the web dashboard both list every entry. Most checks report WARN until the first message arrives, then judge the age of the newest input.

<details>
<summary>Each node's hardware ID</summary>

| Node | Hardware ID |
|---|---|
| `beacon_node` | `gnss_beacon` |
| `shuttle_tf_node` | `tf_broadcaster` |
| `localization_node` | `localization` |
| `lidar_node` | `lidar_perception` |
| `waypoint_node` | `nav_stack` |
| `trajectory_controller` | `control_stack` |
| `carla_bridge_node`, `kinematic_sim_node` | `carla_bridge`, `kinematic_sim` |

Each node page explains when its check reports WARN or ERROR.

</details>

> [!IMPORTANT]
> **Stale data is never sent as fresh.** When its input stops, a node goes silent or says so. It doesn't repeat its last output. `beacon_node` stops publishing `/gnss/*` once an antenna goes quiet, so a dead link looks like silence, not a frozen position. The controller treats that silence as a reason to stop.

### 2.11 Tests and CI

Every push runs the [CI workflow](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/.github/workflows/ci.yml) in the `ros:humble` container. It installs the dependencies with `rosdep` and every `requirements.txt`, builds with colcon and runs `colcon test`. The lint tests are part of the test suite, so a style error fails the build like a broken unit test.

## 3. References

- [ROS 2 Humble: Creating a package](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html)
- [ROS 2 Humble: About Quality of Service settings](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html)
- [ROS 2 Humble: Using parameters in a class](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Using-Parameters-In-A-Class-Python.html)
- [ROS 2 Humble: Launch for large projects](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Using-ROS2-Launch-For-Large-Projects.html)
- [REP 144: ROS package naming](https://www.ros.org/reps/rep-0144.html)
- [`diagnostic_updater`](https://github.com/ros/diagnostics)
