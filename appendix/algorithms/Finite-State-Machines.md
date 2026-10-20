# Finite State Machines

> How a finite state machine keeps a system in one well-defined mode at a time, and why it is a good way to enforce rules about order. Used by: [[dbw_interface]]

## Concepts

<details>
<summary><b>States and transitions</b></summary>

A finite state machine (FSM) is always in exactly one of a fixed set of states. Inputs move it from one state to another along transitions. A transition only exists where the designer drew one. If no transition matches the current input, the machine stays where it is.

The classic example is a coin-operated turnstile.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/fsm-turnstile-dark.svg">
  <img alt="A turnstile with two states, locked and unlocked" src="images/diagrams/fsm-turnstile-light.svg">
</picture>

The turnstile starts locked. A coin unlocks it. A push lets one person through and locks it again. Pushing a locked turnstile does nothing, and a second coin is simply kept. Four arrows describe every possible situation.

</details>

<details>
<summary><b>State register, next-state logic and output logic</b></summary>

FSMs come from digital logic design, where they describe sequential circuits. Every FSM has three parts.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/fsm-parts-dark.svg">
  <img alt="The three parts of an FSM: next-state logic, state register and output logic" src="images/diagrams/fsm-parts-light.svg">
</picture>

A state register holds the current state. On every clock tick, the next-state logic picks the next state from the current state and the inputs. The output logic sets the outputs. The register is the only memory. Everything else is a pure function of the state and the inputs.

The same structure fits software. A variable holding an enum value is the register. A function called once per control cycle is the clock tick. An `if`/`elif` chain or a lookup table is the next-state logic, and a second block maps the state to outputs.

</details>

<details>
<summary><b>Moore and Mealy machines</b></summary>

The two classic kinds of FSM differ in what the outputs depend on.

| Kind | Outputs depend on | Effect |
|---|---|---|
| Moore | the state only | Outputs change only when the state changes. They are steady and easy to reason about |
| Mealy | the state and the inputs | Outputs react to the inputs within the same tick. Often fewer states are needed |

In the diagram of the three parts, the dashed line from the inputs to the output logic is what makes a machine Mealy. Real controllers often mix the two. A discrete output, such as a gear, follows the state alone. A continuous output, such as a brake level, also scales with the input.

</details>

<details>
<summary><b>Enforcing rules with missing edges</b></summary>

An FSM fits software that must follow rules about order, like "stop before you change direction". The rule becomes a missing edge in the state diagram.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/fsm-missing-edge-dark.svg">
  <img alt="There is no edge from FORWARD to REVERSE, so the machine must stop first" src="images/diagrams/fsm-missing-edge-light.svg">
</picture>

There is no arrow from `FORWARD` to `REVERSE`. However the inputs change, the machine has to pass through a stopping state first, and it can only leave that state once the stop condition is true. So the controller can't break the rule even if it asks to. This is easier to check than a set of scattered `if` statements, because a reviewer only has to look for the missing edge.

</details>

<details>
<summary><b>Thresholds and dead bands</b></summary>

Inputs such as speeds are noisy real numbers, while states are discrete. A transition like "the vehicle is stopped" needs a threshold. Testing `speed == 0` would almost never be true. A dead band treats every value within a small tolerance of zero as zero.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/fsm-dead-band-dark.svg">
  <img alt="A dead band treats every speed close to zero as zero" src="images/diagrams/fsm-dead-band-light.svg">
</picture>

The tolerance should be larger than the sensor noise, so a standing vehicle doesn't flicker between "stopped" and "moving". It should also be small enough that "stopped" is safe to act on, for example before a gear change. Some designs go further and use hysteresis, with a different threshold to enter a state than to leave it.

</details>

## In our stack

[[dbw_interface]] uses an FSM in its vehicle bridge. Five states (`STANDBY`, `FORWARD`, `REVERSE`, `BRAKING_TO_REVERSE` and `BRAKING_TO_FORWARD`) make sure the shuttle stops before every change of direction. The bridge is ticked once per control cycle at 20 Hz. Its gear output is Moore style and its throttle and brake outputs are Mealy style. A dead band of 0.1 m/s decides both "target is zero" and "stopped". [[dbw_interface]] has the full diagram, the transition table and the output table.

## References

- D. M. Harris and S. L. Harris, *Digital Design and Computer Architecture*, chapter 3 (sequential logic and finite state machines).
- R. Nystrom, *Game Programming Patterns*, chapter "State", a practical guide to FSMs in software: https://gameprogrammingpatterns.com/state.html
