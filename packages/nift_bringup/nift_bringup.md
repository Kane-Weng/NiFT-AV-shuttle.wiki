# nift_bringup

> Holds the shuttle's vehicle constants, which every other package imports, and later the launch file that starts the whole stack. Code: [nift_bringup](https://github.com/Kane-Weng/NiFT-AV-shuttle/tree/main/nift_bringup)

## Role in the stack

```mermaid
flowchart BT
    subgraph bringup["nift_bringup"]
        sc["ShuttleConfig<br/>(frozen constants)"]
        vs["VehicleState<br/>(pose and speed)"]
        launch["system launch"]
    end
    wp[waypoint_node] -->|imports| sc
    ctrl[trajectory_controller] -.->|imports| sc
    ctrl -.->|imports| vs
    launch -.->|starts| stack["all nodes, on the shuttle<br/>or in simulation"]
    classDef later fill:#eeeeee,stroke:#999999,stroke-dasharray: 5 5,color:#555555
    class ctrl,launch,stack later
```

`nift_bringup` sits at the bottom of the package graph. It has no node of its own. It holds what the whole stack shares, so other packages depend on it and it depends on none of them. Grey dashed parts aren't published yet.

Today [[waypoint_node]] imports `ShuttleConfig` to work out the shuttle's turning circle. The trajectory controller imports both classes, and the system launch will start every node. Both arrive in later steps.

## Nodes

None. The package is a Python library plus, later, launch files. `setup.py` lists no executables.

## ShuttleConfig

[`ShuttleConfig`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_bringup/nift_bringup/shuttle_config.py#L23-L44) is a frozen dataclass with the shuttle's geometry and limits. A node creates one and reads its fields.

```python
from nift_bringup.shuttle_config import ShuttleConfig

config = ShuttleConfig()
print(config.wheel_base)  # 2.082
```

The values are physical facts about the vehicle, so they are constants and not ROS parameters (see [[ROS Workspace Design]]). Each one is defined only here, so all nodes agree on it. Because the dataclass is frozen, setting a field raises an error, and no node can change a constant while the stack runs.

| Field | Value | Meaning |
|---|---|---|
| `length`, `width`, `height` | 3.055 m, 1.588 m, 1.905 m | Body size |
| `wheel_base` | 2.082 m | Distance between the front and rear axles |
| `front_overhang`, `rear_overhang` | 0.483 m, 0.490 m | Distance from each axle to the end of the body |
| `wheel_radius`, `wheel_width` | 0.228 m, 0.213 m | Wheel size |
| `wheel_tread` | 0.735 m | Wheel tread |
| `max_steering_angle` | 0.2618 rad (15°) | Steering limit |
| `max_speed` | 4.917 m/s (17.7 km/h) | Speed limit |
| `max_accel`, `max_decel` | 0.8 m/s², 7.0 m/s² | Acceleration and braking limits |
| `mass` | 500 kg | Vehicle mass |
| `cog_height` | 0.658 m | Height of the center of gravity |

The fields fit together. The wheelbase and the two overhangs add up to the body length.

$$
0.483 + 2.082 + 0.490 = 3.055\ \text{m}
$$

Nodes derive other values from these fields. `waypoint_node` computes the minimum turning radius from Ackermann geometry.

$$
R_{min} = \frac{L}{\tan \delta_{max}} = \frac{2.082}{\tan 15^\circ} \approx 7.8\ \text{m}
$$

## VehicleState

[`VehicleState`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_bringup/nift_bringup/shuttle_config.py#L47-L55) is a plain, mutable dataclass for the state that the trajectory controller updates every cycle.

| Field | Meaning |
|---|---|
| `x`, `y` | Position in the `map` frame, from the `map → base_link` transform. The controller treats it as the midpoint between the axles |
| `yaw` | Heading in the `map` frame |
| `vel` | Speed |
| `x_rear`, `y_rear` | Position of the rear axle, because Pure Pursuit steers from the rear axle |

## Launch files

None yet. The system launch, which starts the stack on the shuttle or in the CARLA simulation, is published in a later step. Until then, [[Getting Started]] shows how to run each node on its own.

## Configuration

None. The package has no parameter files. Its values are the constants above.

## Tests

```bash
colcon test --packages-select nift_bringup && colcon test-result --verbose
```

This runs the flake8 and pep257 style checks. The template copyright test is skipped.
