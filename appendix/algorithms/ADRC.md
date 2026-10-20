# ADRC

> Active disturbance rejection control: a speed controller that estimates everything it doesn't know about the vehicle as one disturbance and cancels it. How the extended state observer and the control law work, how two bandwidths tune them, and why this suits a shuttle whose powertrain is a black box. Used by: [[trajectory_controller]], [[longitudinal_test]]

## 1. Concepts

<details>
<summary><b>The problem: a plant we don't know well</b></summary>

A speed controller turns a target speed into a pedal or brake command. A classic PID controller needs gains tuned to the vehicle, and it only reacts to an error once the error is there. A model-based controller needs a good model of the powertrain: motor, gearing, rolling resistance, slope, load. On a research shuttle driven through a vendor's drive-by-wire box, most of that model is unknown.

ADRC, introduced by J. Han and made practical by Z. Gao, takes a different view. Write the speed $`v`$ of the vehicle as a first-order system,

$`\displaystyle \dot v = f(t) + b_0\,u`$

where $`u`$ is the command and $`b_0`$ is a rough guess of how strongly the command accelerates the vehicle. Everything else goes into $`f`$, the **total disturbance**: slope, friction, drag, the load, the motor controller's own behaviour, and also the error in the guess $`b_0`$. ADRC doesn't model $`f`$. It measures it, on line, and subtracts it.

</details>

<details>
<summary><b>The extended state observer</b></summary>

An observer is a small simulation of the plant that runs next to it and is corrected by the measurement. ADRC's observer treats the disturbance as one more state, which is why it is called **extended**. With $`x_1 = v`$ and $`x_2 = f`$, the model is

$`\displaystyle \dot x_1 = x_2 + b_0 u, \qquad \dot x_2 = \dot f \approx 0`$

The observer copies this model and pulls its estimates towards the measured speed $`y`$:

$`\displaystyle \dot{\hat x}_1 = \hat x_2 + b_0 u + l_1 (y - \hat x_1), \qquad \dot{\hat x}_2 = l_2 (y - \hat x_1)`$

If the speed comes out lower than the model predicted, part of the gap goes into $`\hat x_1`$ and the rest accumulates in $`\hat x_2`$. So a hill shows up within a fraction of a second as a negative $`\hat f`$, before it has built up a large speed error.

Placing both observer poles at $`-\omega_o`$ gives $`l_1 = 2\omega_o`$ and $`l_2 = \omega_o^2`$. The single number $`\omega_o`$, the **observer bandwidth**, sets how fast the estimates follow.

In discrete time with a sample period $`T`$, the poles move to $`z_o = e^{-\omega_o T}`$. A common form is the "current" observer, which predicts one step with the model and then corrects with the newest measurement $`y_k`$:

$`\displaystyle \hat x_k = (A_d - L C_d A_d)\,\hat x_{k-1} + (B_d - L C_d B_d)\,u_{k-1} + L\,y_k`$

with $`A_d = \begin{pmatrix}1 & T\\0 & 1\end{pmatrix}`$, $`B_d = \begin{pmatrix}b_0 T\\0\end{pmatrix}`$, $`C_d = \begin{pmatrix}1 & 0\end{pmatrix}`$ and the gains $`L = \begin{pmatrix}1 - z_o^2 \\ (1 - z_o)^2 / T\end{pmatrix}`$.

</details>

<details>
<summary><b>The control law</b></summary>

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/adrc-loop-dark.svg">
  <img alt="The observer estimates speed and total disturbance, and the control law cancels the disturbance" src="images/diagrams/adrc-loop-light.svg">
</picture>

With the estimates in hand, the command is

$`\displaystyle u = \frac{K_p\,(r - \hat v) - \hat f}{b_0}`$

Put this into the plant model. If $`\hat f`$ matches $`f`$, the disturbance cancels and what remains is $`\dot v = K_p (r - v)`$. That is a first-order system with no disturbance at all, whose speed approaches the target $`r`$ with time constant $`1/K_p`$. The controller has turned an unknown plant into a known one.

Two details matter in practice.

- The feedback uses the estimated speed $`\hat v`$, not the raw measurement, so measurement noise is filtered once by the observer.
- The observer must see the command the plant really got. When the command is clipped to the actuator's range, feed the clipped value to the observer. Then $`\hat f`$ stays honest during saturation, and ADRC needs no separate anti-windup.

</details>

<details>
<summary><b>Tuning by bandwidth</b></summary>

Gao's bandwidth parameterization reduces tuning to two numbers and one guess.

| Knob | Meaning | Rule of thumb |
|---|---|---|
| $`\omega_c`$ | closed-loop bandwidth, $`K_p = \omega_c`$ for a first-order loop | as fast as the actuator and its delays allow. The 2% settling time is about $`4/\omega_c`$ |
| $`\omega_o`$ | observer bandwidth | 3 to 10 times $`\omega_c`$. Faster rejects disturbances sooner but passes more sensor noise into the command |
| $`b_0`$ | input gain | the initial acceleration per unit of command, from a step test. Within a factor of about two is often enough |

The guess $`b_0`$ is the most sensitive of the three. Too large, and the controller under-reacts, because it divides by a big number. Too small, and the command is amplified and can oscillate. A $`b_0`$ close to the truth also leaves less work for the observer.

The bandwidth that the plant really allows is set by what the observer can't see: **dead time**. A delay between command and response looks like a disturbance that arrives late, and the observer chases it. A loop much faster than about $`1/\text{delay}`$ then overshoots or oscillates.

</details>

<details>
<summary><b>Why it suits a shuttle with an unknown powertrain</b></summary>

- **Only the order and $`b_0`$ are needed.** Whether the pedal sets torque, or sets a speed that a motor controller then holds, is absorbed in $`f`$. Field tests on our shuttle showed the second, with droop under load ([[longitudinal_test]]). The ADRC kept working without a change of structure.
- **Load and slope change all the time.** Passengers, a ramp in a garage, a damp floor. These shift $`f`$, and the observer tracks them. A fixed-gain PID would have to be retuned or carry a big integral term.
- **Few knobs with a physical meaning.** A bandwidth in rad/s and a ratio are easier to reason about on the vehicle than three PID gains.
- **The same controller in simulation and on the shuttle.** A simulated powertrain will never match exactly. ADRC treats the mismatch as one more disturbance, so the gains carry over better than for a model-based controller.

The limits are just as clear. ADRC can't remove a delay, can't brake harder than the brakes, and can't see an actuator that saturates without telling it.

</details>

## 2. In our stack

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/adrc-config-dark.svg">
  <img alt="Where the three tuning values act inside the controller" src="images/diagrams/adrc-config-light.svg">
</picture>

`ADRCController` in [`longitudinal_controllers.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/controllers/longitudinal_controllers.py) is the discrete current observer and control law above, run at 20 Hz ($`T = 0.05`$ s). [[trajectory_controller]] uses it in its actuation loop, in both AUTONOMOUS and MANUAL. [[longitudinal_test]] runs the same class in its `adrc` and `steer_drive` passes and in its tuner, so a field test exercises the production controller.

- The command $`u`$ is in CAN counts, clipped to ±255. Positive means pedal and negative means brake. The vehicle bridge in [[dbw_interface]] turns it into gear, pedal and brake. So $`b_0`$ has units of m/s² per count.
- The clipped command is stored and fed to the observer on the next step, as recommended above.
- The measured speed is `/gnss/vel`, or the localization filter's speed when that is the source. Its sign is set by the driving direction.

The three tuning values come from `config/adrc_params.yaml`. `longitudinal_test` reads the same file as its defaults, and `--b0`, `--w_cl` and `--k_eso` override them.

<details>
<summary><b>The ADRC parameters and how they map to the theory</b></summary>

| Parameter | Default | Symbol | Where it acts in the code |
|---|---|---|---|
| `adrc.b0` | 0.5 | $`b_0`$ | `Bd` of the observer model, and the divisor of the control law |
| `adrc.w_cl` | 2.0 rad/s | sets $`s_{CL} = -\omega_{cl}`$ | the controller gain, $`K_p = -2 s_{CL} = 2\,\omega_{cl}`$ |
| `adrc.k_eso` | 5.0 | observer pole $`s_{ESO} = k_{eso}\,s_{CL}`$ | the observer gains, $`z_o = e^{s_{ESO} T}`$, $`L = (1 - z_o^2,\ (1 - z_o)^2/T)`$ |
| `vehicle_bridge.zero_speed_tolerance` | 0.1 m/s | none | not ADRC. The speed below which the bridge counts the shuttle as stopped |

With the defaults, $`K_p = 4`$ 1/s, the observer pole is at $`-10`$ rad/s, and $`z_o \approx 0.61`$, so $`L \approx (0.63,\ 3.1)`$.

</details>

> [!NOTE]
> **$`K_p`$ is twice the textbook value.** For a first-order loop, Herbst's discrete ADRC takes $`K_p = -s_{CL} = \omega_{cl}`$. Our code takes $`K_p = -2 s_{CL}`$. So the nominal closed loop is twice as fast as `w_cl` suggests (settling in about $`2/\omega_{cl}`$, not $`4/\omega_{cl}`$), and the observer is only $`k_{eso}/2 = 2.5`$ times faster than the loop. The gains were tuned on the shuttle with this code, so the behaviour is what we measured, and the factor stays. The code comments and `adrc_params.yaml` say so. Read `w_cl` as half the real loop bandwidth.

The shuttle's own limits shape what the controller can do. From the field tests on [[longitudinal_test]]: the drive engages about 1.7 to 1.8 s after a start from standstill, the speed reacts 0.5 to 0.7 s after a pedal or brake change while moving, and the brake gives at most about 0.6 m/s². With the default gains, a 1.0 m/s step reached 90% of the target in about 4 s and then held within 0.05 m/s. Most of those 4 s are the engagement delay.

## 3. References

- J. Han, "From PID to Active Disturbance Rejection Control," *IEEE Transactions on Industrial Electronics*, 56(3), 2009.
- Z. Gao, "Scaling and Bandwidth-Parameterization Based Controller Tuning," *Proceedings of the American Control Conference*, 2003.
- G. Herbst, "A Simulative Study on Active Disturbance Rejection Control (ADRC) as a Control Tool for Practitioners," *Electronics*, 2(3), 2013. The discrete current observer and the pole placement used here, with practical tuning advice.
- R. Miklosovic, A. Radke and Z. Gao, "Discrete Implementation and Generalization of the Extended State Observer," *Proceedings of the American Control Conference*, 2006.
