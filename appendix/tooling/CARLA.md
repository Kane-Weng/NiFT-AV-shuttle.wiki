# CARLA

> How the CARLA simulator works as a server with clients, why we run it in synchronous mode with exactly one client ticking, how its maps relate to OpenDRIVE and to our Lanelet2 map, and where the digital twin comes from. Used by: [[carla_bridge_node]], [[carla_scenario_node]], [[carla_tools]]

## 1. Concepts

<details>
<summary><b>A server and its clients</b></summary>

[CARLA](https://carla.org) is an open-source simulator for autonomous driving research, built on Unreal Engine 4. We use version 0.9.15. It is split in two.

- The **server** is the Unreal program. It holds the world, runs the vehicle physics, renders the cameras and casts the LiDAR rays. It usually runs headless on a machine with a strong GPU.
- **Clients** are programs that connect to it over TCP, usually through the `carla` Python package. By default the server listens for commands on port 2000 and streams sensor data on 2001.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/CARLA-client-server-dark.svg">
  <img alt="Several Python clients talk to one CARLA server over RPC" src="images/diagrams/CARLA-client-server-light.svg">
</picture>

Everything in the world is an **actor**: vehicles, pedestrians, props, sensors, even the spectator camera. A client spawns an actor from a **blueprint**, a template with an ID such as `vehicle.nissan.micra`, `walker.pedestrian.0001`, `static.prop.trafficcone01` or `sensor.lidar.ray_cast`. Blueprints have attributes, such as a LiDAR's channel count, that the client sets before spawning. A sensor is attached to a parent actor and delivers its data to a callback in the client with `listen()`.

Any number of clients may connect at once. They all see the same world, so one client can spawn obstacles while another drives the car.

</details>

<details>
<summary><b>Synchronous mode and the fixed time step</b></summary>

A simulator has two clocks. Wall time is the real clock on the computer. Sim time is the clock inside the world, and it only moves when the simulator computes a step.

In CARLA's default **asynchronous mode**, the server steps as fast as it can, and clients read whatever state is current. That is simple, but nothing lines up. A sensor frame may belong to a different step than the pose you read next to it, and a slow client misses steps without knowing it. Two runs of the same test never give the same result.

In **synchronous mode**, the server waits. The world advances only when a client calls `world.tick()`, and each tick advances it by exactly `fixed_delta_seconds`.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/CARLA-sync-tick-dark.svg">
  <img alt="In synchronous mode the world waits for one client to tick" src="images/diagrams/CARLA-sync-tick-light.svg">
</picture>

<sub>Commands sent between ticks take effect at the next tick.</sub>

Within one tick, every client sees one consistent world. A control sent before the tick is applied for that whole step, and the sensor data that arrives after it belongs to that step. Sensor data arrives a few milliseconds after `tick()` returns, because it streams on a separate channel, so a client that wants the frame of this step waits for it briefly.

A fixed step also keeps the physics stable. CARLA can split each tick into **substeps** for the physics engine. The rule is `max_substep_delta_time × max_substeps ≥ fixed_delta_seconds`. A 0.05 s tick with 10 ms substeps runs five physics steps per tick.

</details>

<details>
<summary><b>Why exactly one client ticks</b></summary>

In synchronous mode, each call to `world.tick()` from any client advances the world. If two clients tick, the world advances twice per cycle. Sim time then runs at double speed, each client misses half the sensor frames, and the order of commands and steps depends on which process the operating system schedules first.

So exactly one client owns time. The others only spawn actors, read state or attach sensors, and they wait for the owner's ticks. Two consequences follow.

- **Destroying actors.** In synchronous mode a destroy takes effect at the next tick. A client that destroys actors while nobody ticks waits until its RPC times out. A clean shutdown therefore switches the world back to asynchronous mode first, then destroys, or sends the destroy commands as a batch that ticks once.
- **Leaving the server clean.** Synchronous mode is a setting of the server, not of the client. If the ticking client dies without switching it off, the world stays frozen for every later client. The ticking client must restore asynchronous mode on every exit path.

</details>

<details>
<summary><b>Sim time in ROS 2</b></summary>

ROS 2 nodes read the time from their clock. With the parameter `use_sim_time: true`, that clock follows the `/clock` topic instead of the system clock. Timers, `now()` and message stamps all use it. See the ROS 2 [clock and time](https://design.ros2.org/articles/clock_and_time.html) design.

A simulator that ticks the world can publish `/clock` after each tick. Then every node runs on sim time. A slow machine slows the whole system down together, and nothing downstream notices. That is what makes simulated results independent of the computer that ran them. The simulator can also run faster than real time, by ticking without waiting, as long as nothing in the loop depends on wall time.

</details>

<details>
<summary><b>Maps, OpenDRIVE and coordinate frames</b></summary>

A CARLA map has two parts. The 3D scene is what the cameras and LiDAR see. The road network is an [ASAM OpenDRIVE](https://www.asam.net/standards/detail/opendrive/) file (`.xodr`), which CARLA uses for waypoints, lanes and traffic rules.

OpenDRIVE describes each road by a **reference line**, built from lines, arcs and spirals, with lanes defined as offsets to its left and right, and with elevation and superelevation along it. Its `<geoReference>` element holds a [PROJ](https://proj.org) string, usually a transverse Mercator projection. That string ties the file's local metres to latitude and longitude. A client can read the whole file at runtime with `Map.to_opendrive()`.

CARLA's world frame is Unreal's frame, which is left-handed. x points forward, y to the right and z up, and yaw is in degrees, clockwise seen from above. CARLA loads the OpenDRIVE, which is right-handed with y pointing north, and flips y. A ROS `map` frame built from Lanelet2's UTM projector is different again. Getting from one to the other goes through latitude and longitude:

```
map (x, y) → UTM inverse → (lat, lon) → .xodr tmerc → (tx, ty) → CARLA (tx, −ty)
```

The two projections don't share north. UTM grid north and the map's true north differ by the grid convergence, which is almost 2° at our site. So a heading must go through the same chain, not just a position.

**Lanelet2 and OpenDRIVE** describe the same roads in different ways. A planner on a Lanelet2 map drives correctly in CARLA only if the two maps agree to centimetres. A Lanelet2 map drawn by hand over aerial imagery can be off by metres in places. A Lanelet2 map converted from the same `.xodr` that CARLA loads agrees by construction. [[Lanelet2 Routing]] covers the Lanelet2 side.

</details>

<details>
<summary><b>Vehicle physics and how a client drives</b></summary>

CARLA vehicles use the PhysX vehicle model of Unreal Engine: an engine with a torque curve, a gearbox, a differential, wheels with tyre friction, suspension, brake torque and a steering limit per wheel. A client reads and changes all of it as a `VehiclePhysicsControl`. CARLA steers the inner front wheel to the commanded fraction of its limit and the outer one less, for Ackermann geometry, and by default reduces the steering at speed.

A client drives a vehicle in one of three ways.

- `apply_control(VehicleControl)` sets throttle, brake and steering from 0 to 1, like pedals. The engine model decides the speed.
- `apply_ackermann_control` sets a target speed and steering angle, and a built-in controller tracks them.
- `set_target_velocity` sets the velocity directly for the next step, while the tyres and the road still decide the lateral motion.

A vehicle that is not a stock blueprint, such as a specific shuttle, needs a CARLA built from source, because new vehicles are cooked into the Unreal content.

</details>

<details>
<summary><b>The digital twin and running the server</b></summary>

The [Mcity Digital Twin](https://github.com/mcity/mcity-digital-twin) is a public, MIT-licensed model of the Mcity test facility at the University of Michigan, released for CARLA (and other simulators). It provides the 3D scene and the OpenDRIVE road network of the real facility. The packaged version is loaded into a stock CARLA 0.9.15 release as extra content, then appears as the map `McityMap_Main`. The content is large and lives in Git LFS.

The common way to run the server is the official Docker image `carlasim/carla:0.9.15` with the twin's content added and the GPU passed through. The twin states a minimum of 6 GB of GPU memory. The server can render off-screen, with no window, which is how a simulation normally runs. A client on the same machine connects over the loopback interface. A client on another machine works too, but then the network sits inside the control loop.

</details>

## 2. In our stack

[[carla_bridge_node]] is the only client that ticks. It sets synchronous mode with a 0.05 s step (20 Hz) and 10 ms physics substeps, publishes `/clock` after each tick, and restores asynchronous mode on every exit path, before it destroys its actors. Every node of the stack runs with `use_sim_time`. With `lockstep` on, each tick also waits for the controller's command for the last published time, so runs repeat exactly.

[[carla_scenario_node]] and every tool in [[carla_tools]] never tick. The scenario node waits until it sees `/clock` move before it spawns, and destroys its actors with a batch that ticks once.

We read the OpenDRIVE georeference from the server at startup and convert through latitude and longitude in [`carla_geo.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_simulation/nift_carla/nift_carla/carla_geo.py). The bridge computes GNSS fixes itself with this chain, because CARLA's own GNSS sensor uses a Mercator approximation. `carla_smoke_test` measures the difference. Our Lanelet2 map, [`lanelet2_odr2024.osm`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/maps/lanelet2_odr2024.osm), is generated from the twin's 2024 OpenDRIVE. That is the world a stock CARLA server with the twin loads, and `carla_check_alignment` finds 506 of its 507 lanelets within 1 m of CARLA's lanes. Our source-built server holds the twin's newer 2025 world, which adds roads such as the north-east roundabout. We don't ship a map of that version.

The bridge drives with `set_target_velocity` for speed, from a speed model fitted to the real shuttle, and with `apply_control` for steering, so tyres and terrain stay with PhysX. The default ego is the shuttle as a native CARLA vehicle, which needs a source-built server. A stock car works too, with a steering map that puts it on the shuttle's turning circle. [[carla_bridge_node]] has the details.

We link the digital twin and never copy it into our repository. On machines without a suitable GPU, [[kinematic_sim_node]] replaces CARLA with a kinematic model and the same interfaces.

## 3. References

- CARLA documentation, version 0.9.15: [foundations](https://carla.readthedocs.io/en/0.9.15/foundations/), [synchrony and time step](https://carla.readthedocs.io/en/0.9.15/adv_synchrony_timestep/), [maps and navigation](https://carla.readthedocs.io/en/0.9.15/core_map/), [Python API](https://carla.readthedocs.io/en/0.9.15/python_api/), [CARLA in Docker](https://carla.readthedocs.io/en/0.9.15/build_docker/).
- A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun. [CARLA: An Open Urban Driving Simulator](https://arxiv.org/abs/1711.03938). CoRL 2017.
- [ASAM OpenDRIVE](https://www.asam.net/standards/detail/opendrive/), the road network standard.
- [mcity/mcity-digital-twin](https://github.com/mcity/mcity-digital-twin), the digital twin and its CARLA setup.
- ROS 2 design: [Clock and Time](https://design.ros2.org/articles/clock_and_time.html).
