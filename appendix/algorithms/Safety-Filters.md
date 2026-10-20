# Safety Filters

> How a safety filter sits after the controller and changes its command only when an obstacle makes that command unsafe. Covers stop filters (a distance rule and a control barrier function) and avoidance filters (potential fields). Used by: [[trajectory_controller]]

## 1. Concepts

<details>
<summary><b>A filter after the controller</b></summary>

A path tracker and a speed controller are built to follow a path well. They know nothing about a pedestrian stepping onto it. One could teach the tracker about obstacles, but then every change to the tracker risks the safety logic, and the other way round.

A **safety filter** keeps the two apart. The controller computes a **nominal** command, the speed and steering it would like. The filter takes that command and the current obstacles and returns a **safe** command. When nothing is near, the safe command is the nominal one. When something is, the filter changes the command as little as it needs to.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/safety_filters-chain-dark.svg">
  <img alt="The safety filter sits between the nominal command and the actuation" src="images/diagrams/safety_filters-chain-light.svg">
</picture>

This layout has three benefits.

- **Separation.** The tracker can be swapped, for example pure pursuit for Stanley, without touching the safety logic.
- **One place to check.** Everything that can slow or stop the vehicle for an obstacle sits in one small function, which is easy to review and to test.
- **Layers.** A soft filter can slow the vehicle smoothly, while a harder check behind it stops the vehicle if the soft one wasn't enough.

A filter usually reports a status as well as the command, for example clear, object detected, or blocked. The rest of the system can show that status and react to it.

</details>

<details>
<summary><b>The driving corridor</b></summary>

Not every obstacle point matters. A point behind the vehicle can't be hit by driving forward. A parked car beside the lane will be passed, not hit, so it shouldn't stop the vehicle. Filters therefore work in the vehicle's own frame and keep only points that matter.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/safety_filters-corridor-dark.svg">
  <img alt="Only points ahead of the shuttle and inside its corridor can slow it down" src="images/diagrams/safety_filters-corridor-light.svg">
</picture>

For each obstacle point, take the vector from the vehicle to it. Its component along the heading is the distance ahead, and its component across is the sideways offset. Points with a negative distance ahead are behind. Points with a sideways offset larger than half the vehicle's width plus a margin are outside the **corridor**. Only points ahead and inside the corridor count for slowing down. The clearance is the smallest distance ahead among them, minus the part of the vehicle in front of its reference point.

A straight corridor is a simplification. In a turn, the vehicle sweeps an arc, so a curved corridor along the planned path is more accurate. A straight one is simpler and errs on the safe side ahead, but it can miss a point that the turn will sweep into.

</details>

<details>
<summary><b>Distance stop: a hard rule with hysteresis</b></summary>

The simplest stop filter sets the speed to zero when the clearance falls below a safe distance, and passes the command through otherwise. The safe distance grows with speed, because a faster vehicle needs longer to stop:

$`\displaystyle d_{safe} = d_{min} + k\,|v|`$

The term $`k\,|v|`$ is a time gap, like the "two-second rule" on a motorway. For it to be safe, it must cover the reaction delay and the braking distance $`v^2 / 2a`$ at the vehicle's real deceleration.

A hard threshold chatters. An obstacle right at the boundary, or noise in its distance, would flip the vehicle between stop and go every cycle. **Hysteresis** fixes that. The filter stops below $`d_{safe}`$, but it only releases once the clearance is above $`d_{safe}`$ plus a buffer.

</details>

<details>
<summary><b>Control barrier functions: a speed cap that shrinks smoothly</b></summary>

A control barrier function (CBF) describes safety as a number that must stay non-negative. Here the natural choice is the margin

$`\displaystyle h = d - d_{min}`$

where $`d`$ is the clearance. The vehicle is safe while $`h \ge 0`$. A CBF filter allows only commands that keep $`h`$ from shrinking faster than a rate proportional to $`h`$ itself:

$`\displaystyle \dot h \ge -\gamma\, h`$

Driving straight at a standing obstacle, $`\dot h = -v`$. So the condition becomes a simple speed cap,

$`\displaystyle v \le \gamma\, h`$

Far away the cap is high and the nominal speed passes. Closer in, the cap falls in proportion to the margin, and the vehicle slows smoothly instead of stopping hard at a line. At $`h = 0`$ the cap is zero. In theory the vehicle approaches the margin exponentially and never crosses it.

The gain $`\gamma`$ sets how late and how hard the slowdown is. Following the cap exactly needs a deceleration of $`\gamma\,v`$. So a kinematic CBF is only as safe as the vehicle's ability to brake that hard. A vehicle with weak brakes needs a small $`\gamma`$, or a CBF built on a model that includes the deceleration limit.

</details>

<details>
<summary><b>Avoidance with artificial potential fields</b></summary>

A stop filter only slows down. An **avoidance** filter also steers. Artificial potential fields, introduced by Khatib for robot arms, treat obstacles as sources of a repulsive force that grows as the vehicle gets closer. The goal or the path pulls the vehicle forward, and the obstacles push it away. The vehicle follows the sum.

As a safety filter, the idea is usually reduced to an offset. Within an influence radius, add a steering offset away from the nearest obstacle, larger the closer it is. At the same time, taper the speed with the clearance, and stop hard below a minimum distance.

Potential fields are cheap and react at once. Their known problems are local minima, where pushes and pulls cancel and the vehicle stops in front of a gap, and oscillation in narrow passages, where two walls push in turn. They also ignore the vehicle's turning radius. They suit low-speed nudging around a small object, not real path planning.

</details>

## 2. In our stack

[[trajectory_controller]] runs exactly one filter, chosen by the `filter_type` parameter, in its 10 Hz path loop in AUTONOMOUS mode. Each filter gets the nominal speed and steering after the node's own speed shaping, the shuttle's pose, and the obstacle points from `/obstacles` moved into the map frame. MANUAL mode bypasses the filter, because the operator is in charge. The code is in [`filters/`](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_control/nift_control/filters).

| `filter_type` | Class | What it does |
|---|---|---|
| `cbf` (default) | `KinematicCBFFilter` | caps the speed at $`\gamma\,h`$, with $`\gamma = 1.0`$ fixed in the node and $`d_{min}`$ = `min_safe_dist`, and never above the speed that can still stop within $`h`$. Steering passes through |
| `distance_stop` | `DistanceStopFilter` | stops below `min_safe_dist` plus the larger of `safe_dist_gain` × speed and the stopping distance, and releases 0.5 m further out. Steering passes through |
| `potential_field` | `PotentialFieldAvoidanceFilter` | steers up to 15° away from the nearest point ahead within 10 m, tapers the speed for corridor points, never faster than it can stop before 2 m, and stops below 2 m. These values are constructor defaults, not parameters |
| `none` | `PassThroughFilter` | passes everything through and never reports an obstacle. The launch uses it when perception is off, and the node logs a warning |

All filters use a straight corridor of half the shuttle's width plus 0.3 m. They measure clearance from `base_link` minus half the shuttle's diagonal, which is a little more than the distance to the front bumper. They report `CLEAR`, `OBJECT_DETECTED` or `BLOCKED`, which the node publishes on its diagnostics. When no obstacle is ahead, each reports the nearest one as infinitely far, so an old close reading can't stop the shuttle again.

Every filter plans its stops with the shuttle's measured braking. Field tests ([[longitudinal_test]]) measured 0.5 to 0.65 m/s² at full brake, with the speed reacting 0.5 to 0.7 s after the command. The filters take the weak end of both, `brake_decel_mps2` (0.5 m/s²) after `brake_delay_s` (0.7 s), so the stopping distance is $`v \cdot 0.7 + v^2 / (2 \cdot 0.5)`$. Before, `cbf` asked for $`\gamma\,v`$ of deceleration, 2 m/s² at 2 m/s.

| Speed | Stopping distance | `cbf` and `distance_stop` start to slow at (before) |
|---|---|---|
| 1.0 m/s | 1.7 m | 3.7 m (3.0 m, 3.5 m) |
| 1.5 m/s | 3.3 m | 5.3 m (3.5 m, 4.25 m) |
| 2.0 m/s | 5.4 m | 7.4 m (4.0 m, 5.0 m) |

<sub>Clearance from the shuttle's edge, with `min_safe_dist` 2 m.</sub>

Behind the filter, the node keeps two harder checks. An obstacle ahead closer than `collision_zone_dist` (0.8 m), in or out of the corridor, triggers SAFE_STOP, which holds full brake until an operator calls `/resume`. And with any filter except `none`, no usable `/obstacles` for `obstacle_timeout_s` also triggers SAFE_STOP, because a filter with no data would see an empty road. Both are described on the node page.

> [!CAUTION]
> **ADRC doesn't brake for a filter.** When a filter lowers the target speed, ADRC eases the pedal over several seconds instead of braking. On the shuttle, ADRC's own stop took 5.2 to 5.4 m from 1.5 m/s. In the [[Web Playground]], with the shuttle's fitted plant at about 1.9 m/s, the pedal stayed on until the collision-zone SAFE_STOP. Until the speed loop brakes when a filter asks, that SAFE_STOP and the safety driver are the backstop.

## 3. References

- A. D. Ames, S. Coogan, M. Egerstedt, G. Notomista, K. Sreenath and P. Tabuada, "Control Barrier Functions: Theory and Applications," *European Control Conference*, 2019.
- K. P. Wabersich et al., "Data-Driven Safety Filters," *IEEE Control Systems Magazine*, 43(5), 2023. A survey of the safety filter idea.
- O. Khatib, "Real-Time Obstacle Avoidance for Manipulators and Mobile Robots," *International Journal of Robotics Research*, 5(1), 1986.
- Y. Koren and J. Borenstein, "Potential Field Methods and Their Inherent Limitations for Mobile Robot Navigation," *IEEE International Conference on Robotics and Automation*, 1991.
- [[Point Cloud Processing]] on how the obstacle points are found.
