# longitudinal_test

> Scripted, guarded test passes on the real shuttle that measure how its speed responds to pedal and brake, check the ADRC speed controller in closed loop, and check the steering response. Also starts the hand tuner and a live monitor window. Package: [[nift_control]]. Code: [`utils/longitudinal_test.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_control/nift_control/utils/longitudinal_test.py)

## 1. Functionality

To tune a speed controller, or to build a simulator that behaves like the vehicle, we need to know how the vehicle answers a command. How fast does the speed rise for a given pedal, and how hard do the brakes stop it? The shuttle's drive-by-wire box doesn't say, so we measure it.

`longitudinal_test` drives the shuttle through short, repeatable passes in a straight line on a closed pad. Each pass starts from standstill, sends a fixed pattern of pedal, brake or ADRC commands, and ends braked and stopped. While it drives, it watches its own distance and speed, and brakes by itself before it runs out of room. At the end it prints one `RESULT` line with the numbers we need, and it publishes its state for a bag and for a live monitor.

The same executable also starts two helpers. `tune` opens a GUI to drive the shuttle by hand through ADRC and change the gains live. `monitor` opens a read-only window that shows the running pass.

> [!CAUTION]
> This tool moves the real shuttle. Run it only on a closed area with a safety driver in the seat, ready to brake or press the E-stop. The physical brake and E-stop always win over the tool.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/longitudinal_test-interfaces-dark.svg">
  <img alt="The test reads GNSS and the CAN acknowledgement and drives the shuttle through CAN frames" src="images/diagrams/longitudinal_test-interfaces-light.svg">
</picture>

The test publishes on `to_can_bus` at 20 Hz, the same topic [[trajectory_controller]] uses. Never run it next to the controller, the tuner or a second test.

<details>
<summary><b>Topics, with one example message each</b></summary>

| Topic | Example | Reads as | Type |
|---|---|---|---|
| `/gnss/vel` (in) | `twist.linear.x 1.02` | moving at 1.02 m/s. The sign is ignored | `geometry_msgs/TwistStamped` |
| `/gnss/fix` (in) | `lat 42.30051, lon −83.69872` | the front antenna's position, for the distance travelled | `sensor_msgs/NavSatFix` |
| `/gnss/heading_deg` (in) | `44.6` | heading 44.6° from north, clockwise. Steering passes only | `std_msgs/Float64` |
| `from_can_bus` (in) | ID `0x301`, steering bytes for 5.0° | the DBW acknowledges a 5° steering command | `can_msgs/Frame` |
| `to_can_bus` (out) | ID `0x101`, FORWARD, brake 0, pedal 70, steering 0 | drive forward at pedal 70 | `can_msgs/Frame` |
| `/long_test/state` (out) | `{"phase": "pedal", "v": 1.02, "dist": 6.3, "stop_dist": 11.9, ...}` | in the pedal phase, 6.3 m from the start, would stop at 11.9 m if it braked now | `std_msgs/String` (JSON) |

</details>

## 3. Design

### 3.1 The tests

Each run is one pass, chosen by a subcommand.

| Test | What it does | What it answers |
|---|---|---|
| `static` | 20 s at rest, NEUTRAL and full brake | GNSS message rates and speed noise at rest |
| `ramp` | releases the brake at pedal 0, then raises the pedal slowly until the shuttle moves | the smallest pedal that moves the shuttle |
| `step` | holds a pedal until the speed levels off, can coast with no pedal or brake, then brakes | the pedal-to-speed response, rolling resistance and braking |
| `adrc` | runs ADRC to a target speed, holds it, then lets ADRC stop | how the production controller tracks a step |
| `steer` | parked, full brake, steps the wheel through a sequence | how the steering acknowledgement follows the command |
| `steer_drive` | ADRC at a low speed, then the steering sequence while moving | the steering response while driving |
| `tune` | the hand tuner GUI | live ADRC tuning. Not a guarded pass |
| `monitor` | the read-only live window | nothing. It only displays |

`adrc` and `steer_drive` build the same `ADRCController` and `NiftVehicleBridge` that [[trajectory_controller]] uses, with the gains from `config/adrc_params.yaml`. So a field pass tests the production code, not a copy.

### 3.2 One pass

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/longitudinal_test-phases-dark.svg">
  <img alt="Every moving pass arms, drives, brakes and holds; any guard trip goes to abort" src="images/diagrams/longitudinal_test-phases-light.svg">
</picture>

A pass waits until GNSS is fresh and the shuttle is at standstill. It then engages FORWARD under full brake for 1 s, and the drive phase starts. The drive phase is the test itself: the pedal ramp, the pedal step and coast, or the ADRC target. It ends by its own rule (the speed levelled off, the hold time is over) or by a soft limit. A planned brake phase follows, at the test's brake count, or ADRC's own stop with a target of 0. Every pass ends with 2 s of NEUTRAL and full brake, then the last frame sent is that hold.

The distance comes from GNSS positions, so the distance guard holds even if the speed has the wrong scale. The integrated speed divided by that distance should be near 1.0, which confirms the speed is in m/s.

### 3.3 Limits and guards

The test always knows where it would stop if it braked now: the distance so far, plus the distance covered during the GNSS age and a reaction time, plus $`v^2 / 2a`$ at an assumed deceleration. The assumed value is deliberately low, 0.8 times the weakest brake we measured.

- **Soft limits** end the drive phase early and let the planned brake follow. They trip at 90% of the speed cap, or when the predicted stop reaches the distance budget minus some brake room.
- **Guards** abort. The test brakes at the abort brake count until the shuttle stops, or for at most 8 s, then holds. A guard trips when the predicted stop reaches the distance budget, when the speed exceeds the cap, or when `/gnss/vel` or `/gnss/fix` is silent too long. `steer_drive` also guards the heading change, plus the turn still to come while braking with the wheel held.
- **Ctrl-C** once aborts the same way. A second Ctrl-C sends one hold frame and quits at once.

An abort or a soft limit never moves the steering, so braking happens on the arc the shuttle is on.

### 3.4 The tuner and the monitor

`longitudinal_test tune` opens a Tkinter window and a live speed plot. The operator sets a target speed and steering with the keys (W, S, A, D or the arrows), and the tuner drives them through ADRC and the vehicle bridge to CAN. The ADRC gains can be changed and applied live, raw CAN frames can be sent, and a button sends the E-stop frame. If the GUI stops sending for 0.5 s, the tuner sends one NEUTRAL and full brake frame and goes quiet. None of the pass guards apply here.

`longitudinal_test monitor` opens a window that listens to `/long_test/state` and GNSS, and publishes nothing. It shows the phase, a distance bar with the predicted stop against the budget, the speed against the cap, and the steering. A small top-down map of the test pad, from `config/garage_pad.yaml`, shows the shuttle, its trail and where it would stop if braked now. It also works with no pass running, for example while [[trajectory_controller]] drives a path.

### 3.5 How the results feed ADRC tuning

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/longitudinal_test-tuning-dark.svg">
  <img alt="How the passes feed the speed controller tuning" src="images/diagrams/longitudinal_test-tuning-light.svg">
</picture>

The open-loop passes (`static`, `ramp`, `step` with and without coast) identify the plant: the speed each pedal settles at and how fast, the deceleration per brake count, the slowdown when coasting, and the delays. A powertrain model for the simulator is fitted to them, so the simulated shuttle answers commands like the real one. The same model, with the real ADRC code in the loop, predicts a closed-loop pass offline. Gains are chosen there, written to `adrc_params.yaml`, and confirmed on the shuttle with `adrc` passes. For ADRC itself the most direct number is $`b_0`$, the initial acceleration per pedal count of a step (see [[ADRC]]).

The first field sessions found that the pedal sets a speed rather than a torque, that the brake is weak, and that the default ADRC gains track well. The details are below.

<details>
<summary><b>What the first field sessions found</b></summary>

The sessions ran in October 2026 on a garage pad about 40 m long, with one person on board.

- **The pedal sets a speed, with droop.** Every step levelled off after 5 to 6 s, at roughly $`v \approx 0.37 + 0.006 \times \text{pedal}`$ m/s uphill, and 13 to 15% higher downhill. Full pedal gives about 2 m/s.
- **Pedal 0 already creeps** forward at about 0.35 m/s once the brake is off. From standstill, the drive engages about 1.7 to 1.8 s after any command.
- **Braking is weak and saturates.** About 0.5 to 0.6 m/s² at most, and no stronger above a brake count of about 40. While moving, the speed reacts 0.5 to 0.7 s after a pedal or brake change. The [[Safety Filters]] plan every stop with the weak end of both, 0.5 m/s² after 0.7 s.
- **The speed was in knots.** The speed-scale check read about 2.0, which led to a fix in [[beacon_node]]. After it, the check read 0.99 to 1.10.
- **ADRC with the default gains tracks without a slow swing.** A 1.0 m/s step reached 90% in about 4 s, peaked at 1.07 and held within 0.05 m/s. ADRC's own stop brakes lightly and is slow: 3.2 m from 1.0 m/s, 5.2 to 5.4 m from 1.5 m/s.
- An offline model, the real ADRC code on a first-order speed-command plant with a 1.7 s engagement delay, predicted those ADRC passes to within about 0.5 s and 0.5 m.

</details>

These numbers also set the tool's own defaults: the 2 m/s speed cap, the assumed deceleration of 0.15 m/s², and the 1 s GNSS timeout.

## 4. Configuration

The ADRC gains come from `config/adrc_params.yaml`, the file [[trajectory_controller]] uses, and `--b0`, `--w_cl` and `--k_eso` override them for `adrc`, `steer_drive` and `tune`. The monitor's pad map comes from `config/garage_pad.yaml`, or from `--pad`. Everything else is a command line option.

<details>
<summary><b>Options shared by the guarded passes</b></summary>

| Option | Default | Meaning |
|---|---|---|
| `--max-dist` | 25 m | distance budget from the start. The area must be clear for this plus about 10 m |
| `--max-speed` | 2.0 m/s | speed cap. The soft limit is at 90% of it |
| `--brake-room` | 5 m | distance kept free for the planned brake before the budget |
| `--abort-brake` | 150 | brake count of an abort |
| `--assumed-decel` | 0.15 m/s² | deceleration the distance guard assumes |
| `--gnss-timeout` | 1.0 s | abort when GNSS is silent this long |

</details>

<details>
<summary><b>Options per test</b></summary>

| Test | Options |
|---|---|
| `static` | `--secs` (20) |
| `ramp` | `--release-secs` (3), `--rate` (5 counts/s), `--max-pedal` (120), `--move-speed` (0.3 m/s), `--brake` (80) |
| `step` | `--pedal`, `--brake` (both required), `--coast` (0 s), `--plateau-hold` (3 s), `--pedal-secs` (20 s) |
| `adrc` | `--speed` (required), `--hold` (5 s), `--drive-secs` (30 s), `--brake` (80), gains |
| `steer` | `--seq` ("angle:secs,…", + is left, default `5:3,0:3`) |
| `steer_drive` | `--seq` (required), `--speed` (1.0), `--runup` (6 m), `--max-turn` (75°), `--drive-secs`, `--brake`, gains |
| `tune` | gains |
| `monitor` | `--pad` |

The target speed of `adrc` and `steer_drive` must be at most 85% of `--max-speed`, so it stays below the soft limit.

</details>

## 5. Failure modes and health

The test refuses to start without fresh GNSS within 10 s, or if the shuttle is moving. Once moving, any guard trip brakes and holds, and the `RESULT` line names the reason in `abort`. The tool publishes no diagnostics. `/long_test/state` and the log are its health output.

<details>
<summary><b>What can go wrong and what the tool does</b></summary>

| Case | What happens |
|---|---|
| no GNSS at start | ends with `error` "no GNSS within 10 s" |
| shuttle not at standstill at start | ends with `error` "not at standstill" |
| GNSS silent during a pass | abort. The possible blind distance is already in the stop prediction |
| predicted stop past the budget, or speed over the cap | abort |
| speed never reads "stopped" (noise at rest) | the brake phase ends after 15 s and reports `brake_timeout` |
| shuttle rolls back after an uphill stop in FORWARD | expected. The brake in FORWARD doesn't hold backward motion; the final NEUTRAL hold does |
| brakes weaker than assumed | the prediction is too short. The monitor shows the travelled distance past the budget, and the operator stops the shuttle |
| another node publishes on `to_can_bus` | the shuttle gets mixed commands. Check that nothing else is running |

</details>

## 6. Running and testing

Bring up the CAN bridge and [[beacon_node]] first, and record a bag of `to_can_bus`, `from_can_bus`, `/gnss/*` and `/long_test/state`. Then, one pass at a time:

```bash
ros2 run nift_control longitudinal_test static
ros2 run nift_control longitudinal_test step --pedal 70 --brake 80 --coast 4
ros2 run nift_control longitudinal_test adrc --speed 1.0 --hold 12
ros2 run nift_control longitudinal_test steer_drive --speed 1.0 --seq 10:2,-10:2,0:3
ros2 run nift_control longitudinal_test monitor      # in a second terminal
ros2 run nift_control longitudinal_test tune          # hand tuning, no guards
```

In simulation, append `--ros-args -p use_sim_time:=true`.

We run passes from no motion to open loop to closed loop. The speed-scale check must read between 0.85 and 1.15 before any ADRC pass, because ADRC uses that speed.

<details>
<summary><b>Fields of the RESULT line</b></summary>

| Field | Meaning |
|---|---|
| `ended_by` | why the drive phase ended: `levelled`, `held`, `time`, `no motion`, `moved`, `creep`, `speed limit`, `distance budget`, `steering done` |
| `max_v` | highest speed. For ADRC, minus the target is the overshoot |
| `levelled`, `plateau_t`, `pedal_end_v`, `pedal_secs` | step: whether and when the speed went flat, and the speed then |
| `coast_end_v`, `coast_secs` | coast: speed at the end and how long it rolled |
| `brake_start_v`, `brake_secs` | planned brake. Their ratio is a low estimate of the deceleration |
| `breakaway_pedal`, `breakaway_t` | ramp: the pedal at which it moved (0 means it crept at pedal 0) |
| `reach90_t`, `adrc_end_v`, `adrc` | ADRC: time to 90% of the target, speed at the end, the gains used |
| `vel_over_pos` | integrated speed over GNSS distance; about 1.0 when the speed is in m/s |
| `ack`, `ack_steps`, `turn_end_deg` | steering: how the 0x301 value followed each step, and the heading change |
| `end_dist`, `abort`, `error` | where it stopped, why it aborted, why it couldn't run |

</details>

Unit tests cover the parts that need no shuttle: `test/test_steer_util.py` checks the steering sequence parser, the heading guard's turn prediction and the acknowledgement analysis, and `test/test_longitudinal_ack.py` checks that the 0x301 steering bytes are decoded with the shared 0x101 decoder.

## 7. Background

- [[ADRC]], the speed controller these passes tune.
- [[trajectory_controller]], which runs the same controller and bridge in production.
- [[dbw_interface]] and [[Drive by Wire]], for the CAN frames and the vehicle bridge.
- [[beacon_node]] and [[GNSS RTK]], for the speed and position the guards rely on.
- [[Safety Filters]], whose stopping assumptions these measurements check.
