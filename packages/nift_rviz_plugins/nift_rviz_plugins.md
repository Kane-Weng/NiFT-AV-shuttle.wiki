# nift_rviz_plugins

> Three RViz panels that turn RViz into the shuttle's operator console: start and stop navigation, drive by keyboard, watch the pose and the health of every node. They work the same on the shuttle and in simulation. Code: [`nift_simulation/nift_rviz_plugins/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_simulation/nift_rviz_plugins)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_rviz_plugins-role-dark.svg">
  <img alt="NavPanel talks to trajectory_controller both ways, TfMonitorPanel reads TF and NodeCheckerPanel reads /diagnostics" src="images/diagrams/nift_rviz_plugins-role-light.svg">
</picture>

RViz is the standard ROS tool for looking at a robot's data in 3D: the map, the planned route, the LiDAR points, the robot model. It can also host panels, small Qt widgets docked beside the 3D view. A panel is a C++ class that RViz loads at run time as a plugin. This package holds three of them, written for the shuttle.

The panels replace a handful of terminal commands. Without them an operator would call `ros2 service call /start_navigation`, run `tf2_echo map base_link` and watch `ros2 topic echo /diagnostics` in three more windows. With them, everything sits next to the map in one window.

`navigation.rviz` in [[shuttle_description]] loads all three, and [[nift_bringup]] opens that config whenever RViz is on. Two of the panels only read. The Navigation panel also commands the shuttle, through the services and the teleop topic of `trajectory_controller` in [[nift_control]].

## 2. Panels

### 2.1 Navigation (NavPanel)

The operator's controls, from top to bottom.

| Control | What it does |
|---|---|
| **Start Navigation** | Calls `/start_navigation`. The controller starts to follow the planned route. The button greys out while the shuttle drives, and in manual mode |
| **Enable Manual / Disable Manual** | Calls `/toggle_manual_mode`. In manual mode the controller drives from the teleop commands instead of the route |
| **Stop** | Calls `/safe_stop`, the soft stop. While navigating or in manual mode, the controller brakes and holds in safe stop |
| **E-STOP** | Calls `/trigger_estop`, the hardware E-stop. The controller sends the E-stop frame and holds full brake. It latches until the controller restarts and the shuttle is power-cycled |
| **Resume Navigation** | Appears only in safe stop, not after an E-stop. Calls `/resume`, which takes the controller back to idle |
| Reply line | Shows the last service reply under the buttons: a tick and the message, or a cross and the reason a request was refused |
| Telemetry box | Shows `/nav_telemetry` as a two-column table. The status value is coloured by mode, so navigating, manual, safe stop and E-stop read at a glance |
| **Speed** and **Steer** | The teleop speed (0.1 to 3.0 m/s) and steering angle (3° up to the 15° full lock) |
| Teleop zone | Click it to drive with WASD or the arrow keys. Space stops. Clicking anywhere else stops the shuttle |
| **View** buttons | Switch the 3D camera to the config's saved views: Chase, Top-down, Map and Orbit |

The panel learns the controller's mode from the `STATUS` line of the telemetry. It splits the line at its colon and trims the value, so the spacing doesn't matter. The buttons change once the controller reports the new mode, not when a button is pressed.

- **Safe stop:** Resume appears, and Start, Manual and Stop grey out.
- **E-stop:** everything but E-STOP greys out, the teleop zone too, and the Start button turns red with "E-STOPPED: restart, then power-cycle". Resume stays hidden, because the controller would refuse it.
- **No telemetry for 2 s** in either view means the controller was restarted or is gone. A restarted controller starts in idle and sends nothing, so the panel leaves the view and says so on the reply line.

Start Navigation shows "Starting..." until the reply. On success it shows "Navigation Running". If the controller refuses, the button comes back and the reply line says why, for example `✖ /start_navigation: Cannot start: no valid path loaded.`

Keyboard teleop works like a steering wheel. W and S set the speed forward or back, and A and D turn the front wheels left or right, in either gear. While the teleop zone has focus, the panel publishes a `geometry_msgs/Twist` on `/teleop_cmd_vel` at 10 Hz. `linear.x` is the speed in m/s and `angular.z` holds the steering angle in radians, not a yaw rate. The first key press also asks for manual mode if the controller isn't in it yet. When the zone loses focus, the panel sends one zero command so the shuttle stops at once.

> [!WARNING]
> **Stop and E-STOP are requests to `trajectory_controller`.** If that node is down, nothing happens, and the reply line says the service isn't available. The physical E-stop on the shuttle is the real safety device.

### 2.2 TF Monitor (TfMonitorPanel)

One line with the shuttle's pose in the map, for example `map → base_link: X: 12.40 | Y: -3.85 | Yaw: 91.2°`. It looks the transform up ten times a second and turns the quaternion into a heading in degrees. When the transform is missing, the line turns into a red "Transform Missing!". That usually means [[shuttle_tf_node]] has no GNSS fix yet, or the beacon is down. The [[Coordinate Frames and TF2]] page explains the transform itself.

### 2.3 System Health (NodeCheckerPanel)

A mark for every entry that any node reports on `/diagnostics`.

| Mark | Level | Shows |
|---|---|---|
| green ● | OK | the name only |
| yellow ▲ | WARN | the name, and the message below it |
| red ✖ | ERROR | the name, and the message below it |
| grey ? | STALE or unknown | the name, and the message below it |

The panel keeps the latest status of each name, so an entry stays on the list after its node stops reporting. The list flows into up to three columns, as many as the panel width allows, and the box is exactly as tall as its content.

## 3. Design

Each panel creates its own small ROS node (`rviz_nav_panel_node`, `rviz_tf_monitor_panel_node`, `rviz_node_checker_panel`). RViz runs its own event loop, so a panel can't call `rclcpp::spin`, which would block the window. Instead, a Qt timer calls `spin_some` every 50 ms (Navigation), 100 ms (TF Monitor) or 200 ms (System Health), and the ROS callbacks run in the window's own thread. The Navigation panel also passes every widget update through `QMetaObject::invokeMethod` with a queued connection, and the System Health panel guards its status map with a mutex, so both stay safe if the callbacks ever move to another thread.

Every timer first checks `rclcpp::ok()`. On Ctrl-C, ROS shuts down before Qt stops the timers, and spinning a node after that throws an exception that would abort RViz.

Sizes are relative to the panel font, never in pixels. RViz doesn't turn on Qt's HiDPI scaling, so a pixel size looks tiny on a 4K laptop screen. Font points scale with the screen's DPI setting, and paddings in `em` follow the font.

## 4. Configuration

The panels have no parameters. The topic and service names are fixed in the code and match `trajectory_controller`. The steering limit of the Navigation panel is a C++ copy of `max_steering_deg` in `vehicle.yaml`, on a line marked `owner: nift_common/vehicle.yaml`. A test in [[nift_common]] checks that it still matches.

To add a panel to another RViz config, use **Panels → Add New Panel → nift_rviz_plugins**. The plugin names are listed in `plugin_description.xml`.

## 5. Tests

The package has no unit tests. We checked the Navigation panel by loading it through pluginlib in an offscreen Qt and driving it with fake telemetry and services. `colcon test` runs the ament C++ linters: uncrustify (the ROS 2 code style), cppcheck, lint_cmake and xmllint. cpplint and the copyright check are switched off in `CMakeLists.txt`.

```bash
colcon build --symlink-install --packages-up-to nift_rviz_plugins
colcon test --packages-select nift_rviz_plugins && colcon test-result --verbose
```
