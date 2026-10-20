# Localization Filter

> How an extended Kalman filter combines a vehicle model with delayed, noisy GNSS fixes into a pose that is current, smooth and honest about its uncertainty. Used by: [[localization_node]]

## 1. Concepts

<details>
<summary><b>Why filter at all</b></summary>

A GNSS receiver with RTK corrections gives positions accurate to a few centimetres (see [[GNSS RTK]]). Using each fix directly as the vehicle's pose still has three problems.

- **Latency.** A fix describes where the antenna was when it was measured. By the time it has travelled through the receiver, a server and the network, the vehicle has moved on. At 3 m/s, 0.15 s of latency is 45 cm.
- **Gaps.** Fixes arrive at about 10 Hz and sometimes stop for a moment, under a tree or when the network stalls. A direct pose freezes in the meantime.
- **Outliers.** One bad fix becomes one bad pose, and the controller reacts to it.

A filter keeps its own **belief** of the state between fixes. A **model** of how the vehicle moves carries that belief forward in time, and each **measurement** pulls it back towards what the sensors see. The belief can be evaluated at any moment, including now. It can be carried through a gap on the model alone. And a measurement that disagrees too strongly with the belief can be recognised and rejected.

</details>

<details>
<summary><b>The Kalman filter in one picture</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_filter-cycle-dark.svg">
  <img alt="Each message is a predict step to its time, a gate, then an update" src="images/diagrams/localization_filter-cycle-light.svg">
</picture>

A Kalman filter stores the belief as a mean $`\mathbf{x}`$ and a covariance $`P`$. The covariance says how unsure the filter is about each part of the state and how those doubts are linked.

1. **Predict.** The model moves the mean forward by $`\Delta t`$. The covariance grows, because the model is not perfect.
2. **Gate.** The filter predicts what the sensor should read, $`h(\mathbf{x})`$, and compares it with the reading $`\mathbf{z}`$. The difference is the **innovation** $`\boldsymbol{\nu}`$.
3. **Update.** If the innovation is plausible, the filter moves the mean part of the way towards the measurement and shrinks the covariance.

An **extended** Kalman filter (EKF) does the same for a model or a sensor that is not linear, such as a vehicle turning on an arc. It linearises them around the current mean with their Jacobians, $`F`$ for the model and $`H`$ for the sensor.

$`\displaystyle P^- = F P F^\top + Q`$

$`\displaystyle S = H P^- H^\top + R, \qquad K = P^- H^\top S^{-1}`$

$`\displaystyle \mathbf{x}^+ = \mathbf{x}^- + K\boldsymbol{\nu}, \qquad P^+ = (I - KH)\,P^-\,(I - KH)^\top + K R K^\top`$

$`Q`$ is the process noise, how much the model may be wrong per step. $`R`$ is the measurement noise. $`S`$ is the expected spread of the innovation, and the gain $`K`$ decides how much of the surprise goes into each state variable. The last line is the **Joseph form** of the covariance update. It gives the same result as the textbook $`(I - KH)P^-`$, but stays symmetric and positive in floating point.

</details>

<details>
<summary><b>The state and the kinematic bicycle model</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_filter-geometry-dark.svg">
  <img alt="The state sits at the rear axle; base_link and the antennas are fixed offsets along the centre line" src="images/diagrams/localization_filter-geometry-light.svg">
</picture>

At low speed a car-like vehicle moves like a **kinematic bicycle**. The rear axle moves along its own heading without sliding sideways, and the front wheel angle $`\delta`$ sets how sharply it turns. That makes the rear axle the natural point for the state.

$`\displaystyle \mathbf{x} = \begin{bmatrix} x & y & \psi & v & \kappa \end{bmatrix}^\top, \qquad \kappa_\text{in} = \frac{\tan\delta}{L}`$

Here $`x, y`$ is the rear axle in the map, $`\psi`$ the heading, $`v`$ the signed speed (negative when reversing) and $`\kappa`$ the curvature, one over the turn radius. $`L`$ is the wheelbase. Any other point on the centre line, such as `base_link` a distance $`b`$ ahead or an antenna a distance $`d`$ ahead, follows from the state by geometry.

With constant $`v`$ and $`\kappa`$ the rear axle drives an exact circular arc. Over a step it covers $`\Delta s = v\,\Delta t`$, turns by $`\Delta\psi = \kappa\,\Delta s`$, and moves along the chord.

$`\displaystyle c = \Delta s\,\frac{\sin(\Delta\psi/2)}{\Delta\psi/2}, \qquad \begin{bmatrix} x \\ y \end{bmatrix} \leftarrow \begin{bmatrix} x \\ y \end{bmatrix} + c \begin{bmatrix} \cos(\psi + \Delta\psi/2) \\ \sin(\psi + \Delta\psi/2) \end{bmatrix}, \qquad \psi \leftarrow \psi + \Delta\psi`$

Using the exact arc instead of a straight step keeps the prediction accurate at full lock, where a small step error adds up quickly.

**Inputs make the model better.** When the filter knows the steering command, the curvature follows it, optionally with a first-order lag $`\tau`$ for the steering actuator. When it doesn't, the curvature is a random walk, and the filter assumes the current turn goes on. A known brake command lowers $`v`$ towards zero. A known gear gives the sign of the speed, which a GNSS receiver can't measure.

**Process noise grows with distance.** Wheel slip and model error build up as the vehicle drives, not as time passes, so the position and heading noise in $`Q`$ is scaled by $`|\Delta s|`$. A parked vehicle stays put with no growing doubt. Only the speed noise grows with time, because throttle and brake changes that the filter is not told about happen in time.

</details>

<details>
<summary><b>Measuring with two antennas</b></summary>

A GNSS antenna mounted a distance $`d`$ ahead of the rear axle, and $`e`$ to the left, reads

$`\displaystyle h(\mathbf{x}) = \begin{bmatrix} x + d\cos\psi - e\sin\psi \\ y + d\sin\psi + e\cos\psi \end{bmatrix}`$

The heading appears in this formula through the lever arm. So a single antenna position already corrects the heading a little, and two antennas far apart pin it down. Each antenna can update the filter on its own, at its own time, without waiting for its partner. This is better than first computing a heading from the pair and then feeding that in, because the two fixes are rarely measured at the same moment.

**Noise that follows the motion.** A fix with a timestamp that is a little off is mostly wrong **along** the direction of travel. The antenna moves at $`u`$, so a timing error $`\sigma_t`$ adds $`u\,\sigma_t`$ along the track and nothing across it. The measurement noise is therefore an ellipse, rotated to the antenna's direction of travel $`\beta`$.

$`\displaystyle R = R(\beta) \begin{bmatrix} \sigma_p^2 + (u\,\sigma_t)^2 & 0 \\ 0 & \sigma_p^2 \end{bmatrix} R(\beta)^\top`$

**Speed.** The receiver also reports its ground speed. In a turn, a point ahead of the rear axle moves faster than the axle, by a factor $`\sqrt{1 + (\kappa d)^2}`$, so the model of the speed reading includes it.

</details>

<details>
<summary><b>Gating outliers</b></summary>

The innovation $`\boldsymbol{\nu}`$ and its expected spread $`S`$ together give the **Mahalanobis distance**, how many standard deviations the reading is from the prediction.

$`\displaystyle d^2 = \boldsymbol{\nu}^\top S^{-1} \boldsymbol{\nu} \;\sim\; \chi^2_k`$

For a correct measurement, $`d^2`$ follows a chi-square distribution with $`k`$ degrees of freedom, the size of the measurement. A threshold at its 99.9 % point (13.8 for a 2D position, 10.8 for a speed) rejects almost no good readings. A rejected reading changes nothing.

Unlike a fixed tolerance, this gate adapts. Right after a good update $`P`$ is small, so a 20 cm jump is rejected. Deep in a gap $`P`$ has grown, so the gate opens wide enough to accept the fix that ends the gap.

A gate can also lock the filter out. If the filter has drifted, or the receiver jumped to a new, consistent solution, every fix fails. A robust filter counts its rejections. When most recent readings fail, it stops trusting both sides, reports it, and restarts from a fresh, self-consistent set of measurements.

</details>

<details>
<summary><b>Measurement time and late messages</b></summary>

A message is only useful at the time it was **measured**. GNSS messages carry a timestamp from the server, which runs on a different clock and arrives after a transport delay. A small clock model learns the offset between the two clocks once many deliveries agree on it, ignores offsets below a deadband, and subtracts the mean age of a fix at its first delivery.

Messages also arrive out of order. The filter keeps a short **logbook** of its posteriors, one per message, covering the last second.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_filter-late-dark.svg">
  <img alt="A late message rewinds the logbook and replays what came after it" src="images/diagrams/localization_filter-late-light.svg">
</picture>

A message newer than the logbook is applied at the end. One that falls between entries rewinds the logbook to its time, is applied there, and the newer messages are replayed on top. The result is the same as if every message had arrived in order. A message older than the whole logbook is dropped as late. The pose for "now" is always a prediction from the newest entry, so the output never lags.

</details>

<details>
<summary><b>The backlog after a GNSS gap</b></summary>

Some GNSS servers keep delivering after a short outage by sending the positions they held back, under fresh timestamps. The first positions after a gap can then be up to the length of the gap older than they look. Taken at face value, they drag the pose backwards, and the filter's speed estimate with it.

The filter keeps a **staleness bound** per antenna. After a gap between two new positions, the bound is the gap length, and it drains as fresh positions come in. A position that falls behind the predicted track is then handled in one of three ways.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/localization_filter-backlog-dark.svg">
  <img alt="Three ways to use a position that may be older than its stamp" src="images/diagrams/localization_filter-backlog-light.svg">
</picture>

1. **Within the usual jitter.** It may or may not be stale. The along-track noise grows by half the bound, so fresh data stays unbiased.
2. **Behind, but by less than the bound.** It is treated as old. The filter walks back along the predicted arc to the time where the position fits, and uses only the component across the track. That still corrects the lateral position and the heading, without pulling the pose back.
3. **Ahead of the prediction, or further behind than the bound allows.** A normal update. The gate then decides.

The speed reading after a gap is just as old, so its noise grows with the bound too.

</details>

<details>
<summary><b>Starting, restarting and the status</b></summary>

**Start.** The filter needs a heading before it can do anything. It waits for a front and a rear fix measured close together, whose distance matches the known antenna spacing. The heading is the direction from rear to front. A restart after a long outage must also agree with the dead-reckoned heading. A swapped pair has the right length but points backwards.

**Status.** A downstream controller needs a simple answer to "can I drive on this?". A clear rule is to base it on the age of the newest accepted fix and the distance driven since.

| Level | Meaning | Typical reaction |
|---|---|---|
| OK | recent fixes agree with the model | drive normally |
| DEGRADED | bridging a short gap, settling after a start, or most fixes rejected | drive slowly |
| LOST | gap too long or too far, or not started | stop |

LOST latches until a new consistent pair restarts the filter, so a filter that has dead-reckoned too far never quietly becomes OK again.

</details>

## 2. In our stack

[[localization_node]] wraps the filter in [`localization_filter.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/localization_filter.py), which has no ROS dependency. It replaces the direct transform of [[shuttle_tf_node]] when the launch selects `ekf`. The choices we made:

- A five-state EKF at the rear axle on exact arcs, with our own steering, gear and brake commands as inputs while the stack drives. We have no wheel odometry or IMU, so the model and the commands are the only source between fixes.
- Each antenna updates on its own, with noise that follows the motion. The GNSS speed is a second measurement.
- Chi-square gates at 99.9 %, a DEGRADED `inconsistent` status when most fixes fail, and restarts from a consistent pair rather than a lock-out.
- A one second logbook for late messages, and the backlog handling above, tuned on recorded drives of the shuttle.
- An OK, DEGRADED and LOST status that [[trajectory_controller]] acts on, with the pose of `base_link` published in the `map` frame of [[Coordinate Frames and TF2]].

## 3. References

- Thrun, Burgard and Fox, *Probabilistic Robotics*, chapter 3 (Gaussian filters, the EKF) and chapter 5 (motion models).
- Welch and Bishop, [An Introduction to the Kalman Filter](https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf), UNC TR 95-041.
- Rajamani, *Vehicle Dynamics and Control*, chapter 2 (the kinematic bicycle model).
- Bar-Shalom, Li and Kirubarajan, *Estimation with Applications to Tracking and Navigation*, on validation gates and out-of-sequence measurements.
- Labbe, [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python), an interactive book with code.
