# nift_bringup

> Starts the whole stack from one launch file, on the shuttle or in simulation. A profile says which parts run, rules and preflight checks catch a bad combination before anything moves, and a small window does the same with clicks. Code: [`nift_bringup/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_bringup)

## 1. Role in the stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/nift_bringup-role-dark.svg">
  <img alt="nift_bringup turns a profile into a running stack of nodes from the other packages" src="images/diagrams/nift_bringup-role-light.svg">
</picture>

<sub>Each outer box is a stage. The packages on the right are the ones whose nodes and launch files nift_bringup starts.</sub>

`nift_bringup` sits at the top of the package graph. It writes no algorithm of its own. Its job is to start the right nodes from the other packages with the right parameters, in the right order, and to refuse to start when the combination can't work.

A full autonomous run needs about a dozen processes: the CAN bridge, the GNSS reader, the pose broadcaster, the LiDAR obstacle detector, the route planner, the trajectory controller, the robot description, RViz and a bag recorder. Some only make sense together. The controller can't steer without a path, and the path can't be planned without a pose. Starting them by hand in eight terminals is slow and easy to get wrong, so we describe each run as a **profile** and let the launch file assemble it.

The vehicle constants used to live here as `ShuttleConfig`. They moved to [[nift_common]], which every package imports. `shuttle_config.py` is now a two-line shim that re-exports them, so older imports keep working.

## 2. Nodes

The package has no ROS node of its own. It installs one executable.

| Executable | What it does |
|---|---|
| [[launcher]] | A desktop window that shows the components on a map, checks them and starts `system.launch.py` with the matching arguments |

The [[launcher]] page also explains the profiles, the rules between components, the preflight checks and how the launch picks the real vehicle or the simulator.

## 3. Launch files

There is one launch file, [`launch/system.launch.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/launch/system.launch.py). It runs in four steps.

1. **Resolve.** It reads the profile from `config/profiles.yaml`, applies the per-run switches such as `perception:=false`, and checks the rules between components. A broken rule, an unknown argument or the retired `sim_mode:=` argument stops the launch with the reason.
2. **Check.** It runs the preflight checks of every enabled component in parallel and prints the results. Any FAIL stops the launch. `checks:=false` skips this step.
3. **Start the inputs.** It starts the vehicle side (the CAN bridge, or the simulator), `beacon_node`, the pose source, `lidar_node`, `robot_state_publisher` and the tools.
4. **Start planning and control.** `waypoint_node` and `trajectory_controller` are held back until `beacon_node` prints `auth_ok`, which means the GNSS server accepted our key. So the vehicle can't move before it knows where it is.

`dry_run:=true` stops after step 2 and prints the plan with the check results. Running the launch with no profile prints the list of profiles.

```bash
ros2 launch nift_bringup system.launch.py                               # list the profiles
ros2 launch nift_bringup system.launch.py profile:=sim_kinematic       # full stack, no CARLA or GPU
ros2 launch nift_bringup system.launch.py profile:=sim                 # full stack in CARLA
ros2 launch nift_bringup system.launch.py profile:=shuttle               # the real vehicle
ros2 launch nift_bringup system.launch.py profile:=none gnss:=true     # one component alone
ros2 launch nift_bringup system.launch.py --show-args                  # every argument
```

> [!NOTE]
> **One map for both.** The default map is `lanelet2_odr2024.osm` from the repo's `maps/` folder, on the shuttle and in simulation. `map_file:=` takes the name of another installed map or a path to any Lanelet2 `.osm` file.

The launch is built with an `OpaqueFunction`, so plain Python decides what to start after the arguments are known. Each component lives in its own module under [`nift_bringup/components/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_bringup/nift_bringup/components). A module returns the launch actions that start the component and, next to them, the checks that test it. Keeping both in one file means a new component can't be added without saying how to check it.

## 4. Configuration

| File | Feeds | Holds |
|---|---|---|
| [`config/profiles.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/config/profiles.yaml) | `system.launch.py`, [[launcher]] | The named profiles: mode, components and optional argument defaults |
| [`profiles.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_bringup/nift_bringup/profiles.py) | `system.launch.py`, [[launcher]] | The component list, the rules between them and every launch argument with its default |

The launch only switches components on and off and picks files. The nodes' own limits stay in their packages, e.g. `beacon_node.yaml` in [[nift_sensor]] and `planning.yaml` in [[nift_control]]. Shared values come from [[nift_common]]: the map origin is the default of `map_origin_lat` and `map_origin_lon`, and the antenna lever arms are passed to `shuttle_tf_node` and `localization_node`, so sim and the shuttle use the same numbers.

The `bag` component records into `nift_bags/<profile>_<date>` at the repo root. The folder is found by walking up from the package to the git checkout.

## 5. Tests

The tests run without hardware, ROS nodes or Qt.

<details>
<summary>The 6 test files</summary>

| Test | Checks |
|---|---|
| `test_profiles.py` | Every rule between components, the localization modes, argument parsing, the default maps, and that every shipped profile resolves |
| `test_launcher_model.py` | The launcher's logic: node states, clicks and what goes off with them, hints, and that the command round-trips through the same rules |
| `test_preflight.py` | The CAN link assessment from `ip -json` output, the outputs check, the report, and the GNSS check against `nift_carla`'s server emulator |
| `test_flake8.py` | Code style |
| `test_pep257.py` | Docstring style |
| `test_copyright.py` | License header. Skipped until the files carry one |

</details>

```bash
colcon build --packages-up-to nift_bringup nift_carla
source install/setup.bash
colcon test --packages-select nift_bringup && colcon test-result --verbose
```

> [!NOTE]
> Several tests resolve the shipped simulation profiles, which name files in `nift_carla`. `nift_carla` depends on `nift_bringup`, so it can't be declared the other way round. Build it too and source the workspace before `colcon test`, as above.
