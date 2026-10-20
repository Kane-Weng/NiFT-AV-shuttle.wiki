# carla_scenario_node

> Reads the obstacles of a scenario file and spawns them as CARLA actors, so a bench run puts a pedestrian, a cone or a parked car exactly where the scenario says. Package: [[nift_carla]]. Code: [`nift_carla/carla_scenario_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_scenario_node.py)

## 1. Functionality

To test perception and the safety filter, we need things in the road. A scenario file lists them in our `map` frame, with a shape and a size. `carla_scenario_node` turns each entry into a CARLA actor at the matching spot in the digital twin, then stays out of the way. It never ticks the world. [[carla_bridge_node]] owns time, and [[CARLA]] explains why only one client may tick.

The same file usually also holds the spawn pose and a list of waypoints. The launch files hand the spawn pose to the bridge and the waypoints to `static_waypoint_publisher` ([[carla_tools]]), so one file describes a whole bench. The node itself reads only the `obstacles:` list.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_scenario_node-interfaces-dark.svg">
  <img alt="carla_scenario_node reads a scenario file and spawns its obstacles in CARLA" src="images/diagrams/carla_scenario_node-interfaces-light.svg">
</picture>

The node has no ROS outputs. It talks to the CARLA server directly.

<details>
<summary>All inputs</summary>

| Name | Example | Reads as | Type |
|---|---|---|---|
| `scenario_file` (parameter) | `config/scenarios/filter_bench.yaml` | The YAML with the `obstacles:` list | file path |
| `/clock` (in) | `3.10` | The bridge is ticking, so the world is ready | `rosgraph_msgs/Clock` |
| CARLA RPC (out) | `spawn walker.pedestrian.0001 at CARLA (45.1, −117.3, 277.4)` | One actor per obstacle | carla Python API |

</details>

A scenario entry looks like this. Positions are metres in the `map` frame, the same as RViz shows, and `yaw` is in radians.

```yaml
obstacles:
  - name:   pedestrian_ahead
    shape:  cylinder
    radius: 0.2
    length: 1.8          # tall cylinder: a pedestrian
    x:      99.50
    y:      127.69
  - name:   parked_car_left
    shape:  box
    size:   [1.8, 0.9, 1.4]
    x:      100.60
    y:      110.63
    yaw:    -1.612
```

## 3. Design

### 3.1 Choosing a blueprint

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_scenario_node-mapping-dark.svg">
  <img alt="How an obstacle entry becomes a CARLA blueprint" src="images/diagrams/carla_scenario_node-mapping-light.svg">
</picture>

The file format comes from our earlier Gazebo bench, which spawned plain cylinders and boxes. CARLA spawns blueprints instead, so the node picks one by shape and size ([`resolve_blueprint`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_scenario_node.py)). A cylinder at least 1.5 m tall becomes a pedestrian, a shorter one a traffic cone. A box at least 1.5 m long becomes a parked car, a smaller one a box prop. An explicit `blueprint:` key overrides the choice.

Each position goes through the same coordinate chain as the bridge's (`map` → WGS-84 → CARLA), so the obstacle appears in CARLA where the YAML puts it in RViz. A `lat` and `lon` pair may replace `x` and `y`. The node finds the ground height with a ray cast from above, because the twin's roads sit far above `z = 0`, and drops each actor a little above it.

After spawning:

- A **parked car** has its physics frozen, so it stays put even when hit. With `physics: true` it simulates physics with the hand brake on.
- A **pedestrian** is invincible by default (`walkers_invincible`), like the rigid cylinder it replaces. With `walk_to: [x, y]` and `speed`, an AI walker controller makes it cross the road. Walkers start `walker_start_delay_s` after spawning.
- `color` is accepted and ignored.

### 3.2 Waiting for the bridge and cleaning up

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/carla_scenario_node-sequence-dark.svg">
  <img alt="The scenario node waits for the bridge, spawns once, and never ticks" src="images/diagrams/carla_scenario_node-sequence-light.svg">
</picture>

The node waits until it has seen two different `/clock` stamps. Two stamps mean the bridge has connected, loaded the map and started ticking, so the world the node connects to is the final one. A 0.5 s timer then tries to connect and spawn, and retries on an RPC error.

In synchronous mode, a plain `destroy()` only takes effect at the next tick, and it is lost if the bridge leaves first. So on <kbd>Ctrl</kbd>+<kbd>C</kbd> the node sends one batch of destroy commands with `apply_batch_sync`, which also ticks when the world is synchronous. It falls back to destroying the actors one by one.

## 4. Configuration

<details>
<summary>All 9 parameters</summary>

| Name | Default | Meaning |
|---|---|---|
| `scenario_file` | required | Absolute path to the scenario YAML |
| `carla_host`, `carla_port` | `localhost`, 2000 | CARLA server |
| `carla_timeout_s` | 60 s | RPC timeout |
| `map_origin_lat`, `map_origin_lon` | from `nift_common/site.py` | Origin of the `map` frame |
| `wait_for_clock` | true | Wait for two `/clock` stamps before connecting |
| `walker_start_delay_s` | 1.0 s | Delay before walkers start moving |
| `walkers_invincible` | true | Pedestrians survive being hit. Per obstacle: `invincible` |

</details>

<details>
<summary>Optional keys per obstacle</summary>

| Key | Meaning |
|---|---|
| `blueprint` | Explicit CARLA blueprint ID, overrides the shape mapping |
| `lat`, `lon` | Position in WGS-84 instead of `x`, `y` |
| `yaw` | Heading in the `map` frame, radians |
| `z_offset` | Extra height above the ground |
| `physics` | A vehicle simulates physics, hand brake on |
| `walk_to`, `speed` | A pedestrian walks to this map point at this speed (default 1.0 m/s) |
| `invincible` | Overrides `walkers_invincible` |

</details>

## 5. Failure modes and health

The node logs and carries on. A missing blueprint or a failed spawn (the spot is taken, for example) skips that obstacle with an error line naming it. An RPC error while spawning retries every 0.5 s. The node has no diagnostics. Check the log for one `Spawned ...` line per obstacle.

> [!WARNING]
> If an RPC error hits after some actors were already spawned, the retry spawns the whole list again. You can end up with duplicates. Restart the node if the log shows a retry after a partial spawn.

## 6. Running and testing

```bash
ros2 launch nift_bringup system.launch.py profile:=sim_filter_bench filter_type:=cbf
ros2 run nift_carla carla_scenario_node --ros-args -p scenario_file:=/abs/path/scenario.yaml
```

The filter bench profile starts the bridge, this node, the static path and the stack. Its scenario, [`filter_bench.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/config/scenarios/filter_bench.yaml), puts a pedestrian 35 m ahead in the lane, a cone 1.8 m to the right at 42 m and a parked car 1.8 m to the left at 52 m. The node has no unit tests of its own. A run shows the actors with `carla_camera_view` ([[carla_tools]]).

[[kinematic_sim_node]] has no world to put obstacles in, so it ignores the `obstacles:` list. Only the spawn pose and the waypoints apply there.

## 7. Background

- [[CARLA]] for actors, blueprints and synchronous mode.
- [[lidar_node]] is what sees these obstacles.
