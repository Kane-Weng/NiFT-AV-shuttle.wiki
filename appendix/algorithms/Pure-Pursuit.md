# Pure Pursuit

> How a vehicle follows a path by always steering towards a point a fixed distance ahead on it, how to choose that distance, and where the method falls short. Also covers the Stanley method, the usual alternative. Used by: [[trajectory_controller]]

## 1. Concepts

<details>
<summary><b>The idea: chase a point on the path</b></summary>

A path tracker turns a list of path points into a steering angle, many times per second. Pure pursuit does this with one simple rule. Pick the point on the path that lies a distance $`l_d`$ ahead of the vehicle, the **lookahead point**. Then steer along the circular arc that starts at the vehicle, leaves in the direction the vehicle is heading, and passes through that point. Next cycle the vehicle has moved, so pick a new point and a new arc.

The name comes from a pursuer that keeps aiming at a moving target. The vehicle never reaches the point, because the point keeps moving ahead along the path. What it does reach is the path.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/pure_pursuit-steps-dark.svg">
  <img alt="Pure pursuit turns the speed, the path and the pose into one steering angle per cycle" src="images/diagrams/pure_pursuit-steps-light.svg">
</picture>

The method is purely geometric. It needs no model of tyres, mass or engine, only the wheelbase. That is why it is the classic first tracker on a low-speed vehicle.

</details>

<details>
<summary><b>The geometry: from the lookahead point to the steering angle</b></summary>

Pure pursuit works from the centre of the **rear axle**. For a car-like vehicle at low speed, the rear axle moves along the tangent of its circle, so the arc in the rule above is the path the rear axle really drives.

Let $`\alpha`$ be the angle between the vehicle's heading and the line to the lookahead point. The arc through the rear axle and the point, tangent to the heading, has a radius $`R`$ with

$`\displaystyle \frac{l_d}{\sin 2\alpha} = \frac{R}{\sin\left(\frac{\pi}{2} - \alpha\right)} \quad\Rightarrow\quad \kappa = \frac{1}{R} = \frac{2 \sin\alpha}{l_d}`$

The left equation is the law of sines in the triangle of the arc's centre, the rear axle and the lookahead point. The curvature $`\kappa`$ grows with the angle to the point and shrinks with the lookahead distance.

The kinematic bicycle model links curvature to the front wheel angle $`\delta`$ through the wheelbase $`L`$, $`\tan\delta = L\kappa`$. So the steering command is

$`\displaystyle \delta = \arctan\left(\frac{2 L \sin\alpha}{l_d}\right)`$

The point is the intersection of a circle of radius $`l_d`$ around the rear axle with the path. On a polyline, each segment from $`p_1`$ to $`p_2`$ is written as $`p_1 + t\,(p_2 - p_1)`$, and the circle condition gives a quadratic in $`t`$. A root with $`0 \le t \le 1`$ is a point on that segment. A tracker takes the root further along the path, on the first segment ahead of the vehicle that has one.

</details>

<details>
<summary><b>Choosing the lookahead distance</b></summary>

The lookahead distance is the one real tuning knob, and it trades accuracy for calm.

| Lookahead | Effect |
|---|---|
| Short | Tracks the path closely and takes corners tightly. Reacts hard to small offsets, so it oscillates, worst at speed and with steering delay |
| Long | Smooth and stable. Cuts corners, because the arc starts bending as soon as the point enters the curve, and responds slowly to an offset |

A fixed distance is too short at speed or too long when slow. The usual fix is to scale it with speed, $`l_d = k\,v`$, clamped between a minimum and a maximum. That keeps the lookahead roughly constant in time, so the vehicle always looks about the same number of seconds ahead.

Two more rules of thumb help.

- The lookahead should not be much shorter than the vehicle's minimum turning radius. Below that, small angles already ask for full lock, so the command saturates and the tracker turns into a bang-bang controller.
- On a path with sharp corners, a long lookahead cuts them by roughly the lookahead distance. If corners matter, slow down before them, which also shortens a speed-scaled lookahead.

</details>

<details>
<summary><b>Limits of pure pursuit</b></summary>

- **Corner cutting.** On an arc of constant curvature, pure pursuit is exact. Wherever the curvature changes, it reacts early, so it turns into a curve too soon and leaves it too late.
- **No dynamics.** The steering angle assumes the wheels reach it at once and the tyres don't slip. Steering lag and higher speeds add overshoot that the geometry knows nothing about. Above city speeds, trackers that model the dynamics (for example model predictive control) take over.
- **Heading is ignored.** Only the position of the lookahead point matters. The vehicle can reach the path at an angle and needs a moment to settle onto it.
- **Far from the path.** If the vehicle is further from the path than $`l_d`$, the circle never meets it. A tracker then needs a fallback, such as aiming at the nearest point ahead.
- **End of the path.** Near the goal, less than $`l_d`$ of path is left. The tracker must aim at the last point, and speed control must take over the stop.

</details>

<details>
<summary><b>The Stanley method</b></summary>

The Stanley method comes from Stanford's entry that won the 2005 DARPA Grand Challenge. It works from the **front axle** instead of the rear, and needs no lookahead point. It uses the nearest path segment to the front axle, and two errors measured there.

- The heading error $`\theta_e`$, the path's direction minus the vehicle's heading.
- The cross-track error $`e`$, the signed sideways distance from the front axle to the path.

$`\displaystyle \delta = \theta_e + \arctan\left(\frac{k\,e}{\max(v, v_{min})}\right)`$

The first term turns the wheels parallel to the path. The second steers back towards the path, harder for a larger offset and softer at higher speed. The floor $`v_{min}`$ keeps the term finite at standstill. Stanley tracks the path more tightly than pure pursuit and doesn't cut corners, but it reacts to noise in the heading and in the pose directly, with no lookahead to smooth it.

</details>

## 2. In our stack

[[trajectory_controller]] steers with pure pursuit, in its 10 Hz path loop. Our choices are these.

- The reference point is the rear axle, half a wheelbase behind `base_link`, which sits mid-wheelbase. The wheelbase $`L`$ is 2.082 m, from `ShuttleConfig`.
- The lookahead grows linearly with speed, from `pure_pursuit_ld_min` (4 m) at standstill to `pure_pursuit_ld_max` (8 m) at `base_speed`. Above that it stays at the maximum.
- The intersection search runs over at most 20 segments ahead of the current path index, so the tracker never looks back. If no segment meets the circle, it aims at the next path point.
- The steering angle is clipped to the shuttle's full lock of ±15°. Full lock is a 7.8 m turning radius, so with a 4 m lookahead the command saturates once $`\alpha`$ passes about 15°.
- The node lowers the target speed when the cross-track error or the steering angle is large, and ramps it down near the goal. That speed shaping is described on the node page.

The code is in [`lateral_controllers.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/controllers/lateral_controllers.py) (`PurePursuitController`).

The same file also has a `StanleyController`, with $`k = 0.5`$ and $`v_{min} = 0.5`$ m/s. The node uses it when its parameter `lateral_controller` is `stanley`. The default is `pure_pursuit`, and Stanley hasn't been tried on the shuttle.

> [!NOTE]
> **Known limitations.** `base_speed` is 3.5 m/s, but under CAN control the shuttle tops out near 2 m/s ([[longitudinal_test]]). So in practice the lookahead stays between 4 m and about 6.3 m. `StanleyController` places the front axle a full wheelbase ahead of `base_link`, but `base_link` sits mid-wheelbase, so its reference point is half a wheelbase too far forward. This matters only if `lateral_controller` selects it.

## 3. References

- R. C. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," Carnegie Mellon University, Robotics Institute, CMU-RI-TR-92-01, 1992.
- J. M. Snider, "Automatic Steering Methods for Autonomous Automobile Path Tracking," Carnegie Mellon University, Robotics Institute, CMU-RI-TR-09-08, 2009. Compares pure pursuit, Stanley and others on the same vehicle.
- S. Thrun et al., "Stanley: The Robot that Won the DARPA Grand Challenge," *Journal of Field Robotics*, 23(9), 2006.
- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012 (chapter 2, the kinematic bicycle model).
- [[Bezier Path Smoothing]] on how the path the tracker follows is built.
