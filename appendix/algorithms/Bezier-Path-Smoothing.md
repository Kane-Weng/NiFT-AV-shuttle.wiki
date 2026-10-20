# Bezier Path Smoothing

> How a cubic Bezier curve joins two poses smoothly, how its control points shape the turn, and how to turn the curve into path points a vehicle can follow. Used by: [[waypoint_node]]

## 1. Concepts

<details>
<summary><b>The cubic Bezier curve</b></summary>

A path planner often has to connect two poses, for example the vehicle and the start of a lane. A straight line connects the positions, but it ignores the directions, so the vehicle would have to turn on the spot. A **cubic Bezier curve** connects the positions and matches both directions, with a smooth bend in between.

<p align="center"><img src="images/bezier-control-points.svg" alt="A cubic Bezier curve with its four control points, control polygon, convex hull and end tangents" width="700"></p>

The curve is defined by four **control points**. It starts at $`P_0`$ and ends at $`P_3`$. The two middle points $`P_1`$ and $`P_2`$ are handles. The curve doesn't pass through them, but it is pulled towards them. A parameter $`t`$ runs from 0 at the start to 1 at the end, and each value of $`t`$ gives one point on the curve.

$`\displaystyle B(t) = (1-t)^3 P_0 + 3(1-t)^2 t\, P_1 + 3(1-t) t^2 P_2 + t^3 P_3, \qquad 0 \le t \le 1`$

The four weights in front of the points always add up to 1. So every point of the curve is a weighted average of the control points, and the curve never leaves their convex hull, the shaded area in the figure. That makes it easy to predict roughly where the curve will go.

</details>

<details>
<summary><b>Control points set the end directions</b></summary>

The derivative of the curve at its ends is

$`\displaystyle B'(0) = 3\,(P_1 - P_0), \qquad B'(1) = 3\,(P_3 - P_2)`$

So the curve leaves $`P_0`$ heading straight towards $`P_1`$, and arrives at $`P_3`$ coming from the direction of $`P_2`$. This is the property that matters for path planning. To start along a heading $`\theta_0`$ and end along a heading $`\theta_3`$, put the handles on those headings.

$`\displaystyle P_1 = P_0 + h \begin{pmatrix}\cos\theta_0 \\ \sin\theta_0\end{pmatrix}, \qquad P_2 = P_3 - h \begin{pmatrix}\cos\theta_3 \\ \sin\theta_3\end{pmatrix}`$

Only the handle length $`h`$ is left to choose. A common choice is a fixed fraction $`k`$ of the straight distance $`d = |P_3 - P_0|`$, so $`h = k\,d`$. This keeps the curve's shape the same when the whole problem is scaled up or down. The next concepts show that the choice of $`k`$ decides how tight the turn is.

</details>

<details>
<summary><b>De Casteljau's construction</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/bezier_smoothing-de-casteljau-dark.svg">
  <img alt="De Casteljau's construction, three rounds of interpolation down to B(t)" src="images/diagrams/bezier_smoothing-de-casteljau-light.svg">
</picture>

There is a way to find a point on the curve with a ruler alone. Pick a value of $`t`$. On each of the three control polygon edges, mark the point a fraction $`t`$ of the way along it. That gives $`Q_0`$, $`Q_1`$ and $`Q_2`$. Repeat on the two edges between them to get $`R_0`$ and $`R_1`$, and once more between those. The last point is $`B(t)`$. Each arrow pair in the diagram is one such linear interpolation, $`(1-t)\,A + t\,B`$.

The construction is numerically stable, and it also splits the curve in two at $`t`$. The line from $`R_0`$ to $`R_1`$ is the tangent at that point. It is the usual way to draw and subdivide Bezier curves in graphics software.

</details>

<details>
<summary><b>Handle length and the circle</b></summary>

<p align="center"><img src="images/bezier-handle-length.svg" alt="Three cubic Bezier curves through the same 90 degree corner with different handle lengths, compared with a circular arc" width="700"></p>

The figure turns a 90° corner with legs of length $`L`$, using three handle lengths. Short handles let the curve straighten early and then turn hard near the ends. Long handles push the curve deep into the corner, where it then turns hard in the middle. In between there is a handle length that makes the curve almost a circular arc. For an arc of angle $`\theta`$ and radius $`r`$, that length is

$`\displaystyle h = \tfrac{4}{3}\tan\left(\tfrac{\theta}{4}\right) r`$

For 90° this is $`h \approx 0.552\,r`$, or about $`0.39\,d`$ in terms of the chord. The tightest radius on each curve, as a fraction of the leg length $`L`$, is listed below.

| Handles | Tightest radius |
|---|---|
| circular arc | 1.00 L |
| 0.30 d | 0.47 L |
| 0.39 d | 0.99 L |
| 0.50 d | 0.63 L |
| 0.70 d | 0.27 L |

The arc has the largest smallest radius of all these curves, which is what a vehicle with a limited steering angle wants. Handles that are too short or too long both make the turn tighter.

</details>

<details>
<summary><b>Curvature and turning radius</b></summary>

**Curvature** $`\kappa`$ says how fast a path bends. It is the inverse of the radius of the circle that best fits the path at that point, $`\kappa = 1/R`$. A straight line has $`\kappa = 0`$. For a curve given by $`x(t)`$ and $`y(t)`$,

$`\displaystyle \kappa(t) = \frac{|x'(t)\,y''(t) - y'(t)\,x''(t)|}{\left(x'(t)^2 + y'(t)^2\right)^{3/2}}`$

At the start of a cubic Bezier this simplifies to

$`\displaystyle \kappa(0) = \frac{2}{3}\,\frac{|(P_1 - P_0) \times (P_2 - P_1)|}{|P_1 - P_0|^3}`$

so the curve starts straight when $`P_0`$, $`P_1`$ and $`P_2`$ lie on one line.

A car-like vehicle can't follow any curvature. With wheelbase $`L`$ and maximum steering angle $`\delta_{max}`$, the Ackermann geometry gives a minimum turning radius

$`\displaystyle R_{min} = \frac{L}{\tan \delta_{max}}`$

A path is only drivable where $`R \ge R_{min}`$. On sampled points, the radius can be estimated from three points as the radius of the circle through them, $`R = \frac{abc}{4A}`$, with $`a`$, $`b`$, $`c`$ the sides and $`A`$ the area of their triangle. Collinear points give an infinite radius.

</details>

<details>
<summary><b>Smoothness at the joins</b></summary>

A planned path is often a chain of pieces, such as a curve, then lane centerlines, then another curve. How smooth the joins are matters for the controller.

| Level | What matches at the join | What the vehicle feels |
|---|---|---|
| $`G^0`$ | position | a corner, the vehicle must stop to turn |
| $`G^1`$ | position and direction | no corner, but the curvature can jump, so the steering wheel would have to jump |
| $`G^2`$ | position, direction and curvature | steering changes smoothly |

A Bezier curve whose end handle points along the next segment gives $`G^1`$. It gives $`G^2`$ to a straight segment only if its end curvature is 0, which needs $`P_1`$, $`P_2`$ and $`P_3`$ on one line at that end. A path tracker such as pure pursuit smooths small jumps in curvature, so $`G^1`$ is often good enough at low speed.

</details>

<details>
<summary><b>Sampling, resampling and thinning</b></summary>

A controller needs a list of points, so the curve must be sampled. The easy way is equal steps in $`t`$. Equal steps in $`t`$ are not equal steps in distance, though. The points bunch up where the curve turns and spread out where it is straight. In the handle length figure the blue dots show this. With legs of 10 m, the gaps between the 8 samples run from 3.3 m at the ends down to 1.4 m in the corner.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/bezier_smoothing-sampling-dark.svg">
  <img alt="From the curve to path points, by resampling or by thinning" src="images/diagrams/bezier_smoothing-sampling-light.svg">
</picture>

Two ways to get from there to the final list are common.

- **Resampling by arc length.** Sample densely, add up the distance along the samples, then place points every $`\Delta s`$ metres by interpolating. Spacing is even, and corners keep their shape.
- **Thinning.** Keep every $`N`$th point, plus the last one so the goal survives. It is cheap, but it ignores geometry. On a short curve it can drop almost every point, so a tracker then cuts the corner between the few that are left.

</details>

## 2. In our stack

[[waypoint_node]] uses cubic Bezier curves in four places. The entry curve joins the shuttle to the first lane point, the exit curve joins the last lane point to the goal, and the direct curve joins the shuttle to the goal when the map is skipped. At a lane change an S-curve moves the path across to the new lane. Our choices are these.

- Handles are $`h = 0.7\,d`$ along the start and end headings ([`cubic_bezier_pts`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/geometry.py#L88-L124)).
- Each curve is sampled in `bridge_bezier_pts` equal steps of $`t`$ (8 by default). Ends less than 0.1 m apart give a straight segment, and the node skips entry and exit curves shorter than 0.5 m.
- The joined path is thinned with a stride of `path_downsample_stride` (5 by default), keeping the last point ([`downsample_path_points`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/geometry.py#L140-L164)). The direct curve is not thinned.
- The joins to the lane are $`G^1`$. The entry curve arrives along the lane's first segment, and the exit curve leaves along its last segment.
- Lane change S-curves have handles of $`d/3`$ and a point every metre. Between straight lanes that is close to the smoothstep profile, so a 3.5 m move over 20 m bends at about 19 m at its ends. The planner tries longer S-curves, up to 60 m, until the tightest radius is at least 8.55 m (the 7.8 m with a 10% margin), as far as the route leaves room.
- Every published path goes through the three-point radius check ([`circumradius`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_waypoint/nift_waypoint/utils/geometry.py#L17-L52)), before thinning. A curve below the shuttle's 7.8 m minimum radius gives a warning and a WARN status, but the path is published as it is.

> [!WARNING]
> **Our curves can be tighter than the shuttle can turn.** With $`k = 0.7`$, a 90° corner with 10 m legs has a tightest radius of about 2.7 m. An entry curve that shifts the shuttle 3.5 m sideways over 10 m has about 2.7 m too, and over 20 m about 7.5 m. All are below the 7.8 m the shuttle needs. The shuttle then can't follow the curve exactly and drives a wider line. The node now warns about such a curve but doesn't change it. Handles near $`0.39\,d`$ would fix most of this.

## 3. References

- G. Farin, *Curves and Surfaces for CAGD: A Practical Guide*, 5th ed., Morgan Kaufmann, 2002.
- M. Kamermans (Pomax), "A Primer on Bézier Curves," https://pomax.github.io/bezierinfo/
- D. González, J. Pérez, V. Milanés and F. Nashashibi, "A Review of Motion Planning Techniques for Automated Vehicles," *IEEE Transactions on Intelligent Transportation Systems*, 2016.
- A. Riškus, "Approximation of a cubic Bezier curve by circular arcs and vice versa," *Information Technology and Control*, 2006.
- R. Rajamani, *Vehicle Dynamics and Control*, 2nd ed., Springer, 2012 (chapter 2 on the kinematic bicycle model and Ackermann steering).
