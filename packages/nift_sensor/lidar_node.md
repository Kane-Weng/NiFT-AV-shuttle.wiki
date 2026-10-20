# lidar_node

> Turns each LiDAR scan into a few 2D obstacle outlines that the controller can reason about. Package: [[nift_sensor]]. Code: [`nift_sensor/lidar_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py)

## Functionality

A LiDAR sees everything around the shuttle as a cloud of tens of thousands of 3D points, many times per second. The controller can't use that directly. It needs to know where the obstacles are, as simple shapes on the ground. `lidar_node` closes that gap. For every scan it removes the road, keeps the region in front of the shuttle, groups the remaining points into objects, and outlines each object as a 2D polygon. The trajectory controller's safety filters then slow down or stop for those polygons.

The general algorithms (voxel grid, RANSAC, DBSCAN, convex hull, rigid transforms) are explained in [[Point Cloud Processing]]. This page covers how the node puts them together.

## Interfaces

```mermaid
flowchart LR
    drv["LiDAR driver<br/>or simulator"] -->|"/scan"| node["lidar_node"]
    urdf["robot_state_publisher"] -->|"/tf_static<br/>base_link → velodyne"| node
    node -->|"/obstacles"| ctrl["trajectory_controller<br/>(safety filters)"]
    node -.->|"/ground_points<br/>/nonground_points<br/>/front_points<br/>/roi_visual"| rviz["RViz"]
    node -.->|"/diagnostics"| diag["diagnostics"]
```

| Direction | Name | Type | Rate | Meaning |
|---|---|---|---|---|
| in | `/scan` (param `input_topic`) | `sensor_msgs/PointCloud2` | per scan, about 10 Hz | Raw cloud in the LiDAR frame |
| in | TF `base_link → velodyne` (frame from param `lidar_frame`) | static transform | once | Pose of the LiDAR on the vehicle, from the URDF |
| out | `/obstacles` (param `obstacles_topic`) | `geometry_msgs/PolygonStamped` | one or more per scan | One polygon per obstacle in `base_link`, or one empty polygon for "nothing ahead" |
| out | `/ground_points` | `sensor_msgs/PointCloud2` | per scan | Points removed as ground (debug) |
| out | `/nonground_points` | `sensor_msgs/PointCloud2` | per scan | Points left after ground removal (debug) |
| out | `/front_points` | `sensor_msgs/PointCloud2` | per scan | Points inside the crop box (debug) |
| out | `/roi_visual` | `visualization_msgs/Marker` | 1 Hz | Red wireframe of the crop box |
| out | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | Health under the name `Obstacle Detection` |

The subscription keeps a queue of 2 scans, so a slow pipeline drops old scans instead of falling behind. The obstacle publisher keeps a queue of 50, enough for every polygon of one scan.

## Design

### The pipeline

```mermaid
flowchart TD
    scan["/scan"] --> read["Read x, y, z<br/>skip NaNs"]
    read --> voxel["1 Voxel downsample"]
    voxel --> ransac["2 RANSAC ground removal"]
    ransac --> roi["3 ROI crop<br/>(LiDAR frame)"]
    roi --> few{"Enough points<br/>to cluster?"}
    few -->|no| clear["Publish empty polygon"]
    few -->|yes| tf{"4 TF base_link → velodyne<br/>available?"}
    tf -->|no| drop["Drop the scan<br/>log a warning"]
    tf -->|yes| gate["5 Height gate<br/>(optional)"]
    gate --> dbscan["6 DBSCAN in 2D"]
    dbscan --> size["7 Size filter per cluster"]
    size --> hull["8 Convex hull per cluster"]
    hull --> any{"Any obstacle<br/>published?"}
    any -->|yes| pub["9 One PolygonStamped<br/>per obstacle"]
    any -->|no| clear
```

The whole pipeline runs inside the scan callback ([L261-L375](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L261-L375)). Each scan runs through these steps in order.

1. **Voxel downsample.** Points are snapped to a grid of 5 cm cubes, and the first point in each cube is kept ([`voxel_downsample`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L67-L78)).
2. **Ground removal.** Open3D's RANSAC finds the largest plane and removes every point within 15 cm of it ([`ransac_ground_segmentation_o3d`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L81-L94)). This runs in the tilted LiDAR frame, which is fine because RANSAC accepts a plane of any slope.
3. **ROI crop.** Only points inside a box in front of the sensor are kept, from 0.3 m to 12 m ahead and 4 m to each side ([L294-L304](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L294-L304)). The box is in the LiDAR frame, so it tilts with the sensor. If fewer than `min_cluster_size` points are left, the node publishes the empty polygon and stops here.
4. **Transform to `base_link`.** The remaining points are rotated and moved into the vehicle frame with the full 3D transform, which corrects for the sensor's 15° tilt ([L320-L331](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L320-L331)). The transform comes from the shuttle's URDF, so it never depends on localization.
5. **Height gate.** When `min_obstacle_height` is above 0, points lower than that height above the ground are dropped ([L333-L340](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L333-L340)). The height above the ground is the point's z in `base_link` plus `base_link_height`. This catches road surface that a single flat plane misses on crowned or sloped roads. It is off by default.
6. **Clustering.** DBSCAN groups the points by their x and y position only, in the flat vehicle frame ([`dbscan_2d_sklearn`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L97-L109)).
7. **Size filter.** Clusters with fewer than `min_cluster_size` points or more than `max_cluster_size` points are discarded. A huge cluster is usually ground that leaked through.
8. **Outline.** Each remaining cluster becomes a convex hull ([`convex_hull_2d_scipy`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L112-L124)). Hulls with fewer than `min_hull_points` corners are skipped. If Qhull fails, for example on points in a line, the raw points are used instead.
9. **Publish.** Each hull is published as its own `PolygonStamped` on `/obstacles`, in `base_link`, with the scan's timestamp ([L346-L369](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L346-L369)).

> [!NOTE]
> Ground removal comes before the crop on purpose. RANSAC needs a large patch of road to find the plane, and the crop box would hide most of it.

### Correcting the tilt

```mermaid
flowchart LR
    pts["Points in velodyne<br/>(tilted 15° down)"] -->|"lookup_transform<br/>(base_link, velodyne)"| q["Quaternion → 3×3 R"]
    q --> apply["p' = R p + t<br/>for all points at once"]
    apply --> flat["Points in base_link<br/>xy-plane level"]
```

The node looks up the latest `base_link → velodyne` transform for every scan. [`apply_transform_3d`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L127-L145) turns its quaternion into a rotation matrix and applies rotation and translation to the whole array in one product. Only after that does the node drop z. Doing it the other way round would place obstacles at the sensor's height about 3% too close (see [[Point Cloud Processing]]).

### The output contract

```mermaid
sequenceDiagram
    participant L as lidar_node
    participant C as trajectory_controller
    Note over L: scan at t1, two obstacles
    L->>C: polygon A (stamp t1)
    L->>C: polygon B (stamp t1)
    Note over C: obstacles = {A, B}
    Note over L: scan at t2, one obstacle
    L->>C: polygon C (stamp t2)
    Note over C: new stamp, obstacles = {C}
    Note over L: scan at t3, nothing ahead
    L->>C: empty polygon (stamp t3)
    Note over C: obstacles = {}
```

Every scan produces at least one message on `/obstacles`, unless the TF lookup fails. A scan with obstacles publishes one polygon per obstacle, all with the scan's timestamp. A scan with no obstacles publishes a single empty polygon ([`_publish_clear`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L377-L383)). The trajectory controller adds up the polygons that share a timestamp, replaces them all when a new timestamp arrives, and clears them on an empty polygon.

> [!IMPORTANT]
> A consumer must never keep an obstacle forever. Without the empty "clear" polygon, an obstacle that drove away would stay in the controller's memory and keep the shuttle stopped.

## Configuration

The node declares every parameter with a code default ([L157-L184](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L157-L184)). [`config/perception.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/perception.yaml) overrides most of them for the real shuttle. The file is keyed by the node name `lidar_node`, so it applies only when the node runs under that name. The system launch in [[nift_bringup]] (published later) starts it that way. Started with a plain `ros2 run`, the node is called `LidarObstacleNode`, and the file is ignored unless the name is remapped as shown under Running and testing.

Each group of parameters acts on one stage of the pipeline.

```mermaid
flowchart LR
    io["Topics and frame<br/>input_topic, lidar_frame"] -.-> s1
    s1["Voxel"] --> s2["RANSAC"] --> s3["ROI crop"] --> s4["TF"] --> s5["Height gate"] --> s6["DBSCAN"] --> s7["Size filter"] --> s8["Hull"]
    p1["voxel_size"] -.-> s1
    p2["ransac_*"] -.-> s2
    p3["roi.*"] -.-> s3
    p5["min_obstacle_height<br/>base_link_height"] -.-> s5
    p6["dbscan_*"] -.-> s6
    p7["min/max_cluster_size"] -.-> s7
    p8["min_hull_points"] -.-> s8
```

| Group | Parameter | `perception.yaml` | Code default | Effect |
|---|---|---|---|---|
| Topics | `input_topic` | | `/scan` | Input cloud |
| | `obstacles_topic` | | `/obstacles` | Output polygons |
| | `lidar_frame` | | `velodyne` | Source frame for the TF lookup |
| | `publish_debug_clouds` | | `true` | Publish the three debug clouds |
| Voxel | `voxel_size` | 0.05 m | 0.1 m | Size of the downsampling cubes |
| RANSAC | `ransac_distance_threshold` | 0.15 m | 0.15 m | Points this close to the ground plane count as ground |
| | `ransac_max_iterations` | 120 | 120 | RANSAC tries per scan |
| ROI crop | `roi.min_x` / `roi.max_x` | 0.3 / 12.0 m | same | Forward range of the crop box |
| | `roi.min_y` / `roi.max_y` | −4.0 / 4.0 m | same | Side range of the crop box |
| | `roi.min_z` / `roi.max_z` | −1.5 / 2.0 m | same | Height range of the crop box, in the sensor frame |
| Height gate | `min_obstacle_height` | | 0.0 m | Height gate threshold, 0 turns it off |
| | `base_link_height` | | 0.9525 m | Height of `base_link` above the ground, from the URDF |
| DBSCAN | `dbscan_eps` | 0.6 m | 0.45 m | DBSCAN neighbourhood radius |
| | `dbscan_min_points` | 3 | 8 | Points needed to form a cluster core |
| Size filter | `min_cluster_size` / `max_cluster_size` | 3 / 5000 | 8 / 5000 | Allowed cluster sizes. `min_cluster_size` also sets the early exit after the crop |
| Hull | `min_hull_points` | 3 | 3 | Fewest corners for a valid outline |

Lower `dbscan_min_points` and `min_cluster_size` values catch smaller objects, but they also let more stray points through as obstacles. A larger `dbscan_eps` merges nearby objects into one outline. Parameters are read once at startup, so a change needs a restart.

## Failure modes and health

```mermaid
stateDiagram-v2
    state "WARN<br/>Waiting for initial PointCloud data" as Waiting
    state "OK<br/>Processing normal" as OK
    state "ERROR<br/>PointCloud STALE" as Stale
    [*] --> Waiting
    Waiting --> OK: first scan
    OK --> Stale: no scan for 2 s
    Stale --> OK: scan arrives
```

The node reports its health through ROS diagnostics under the name `Obstacle Detection` ([L240-L259](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L240-L259)). It warns while it waits for the first scan, and it reports an error when no scan has arrived for more than 2 seconds. Each report also carries `Last Obstacle Count`.

| Problem | What the node does | What you see |
|---|---|---|
| No scans | Nothing to process | Diagnostics go to ERROR after 2 s. `/obstacles` is silent |
| TF `base_link → velodyne` missing | Drops every scan and logs a warning | `/obstacles` is silent, even though the debug clouds still update |
| Scan with nothing in the crop box | Publishes one empty polygon | Consumers clear their obstacles |
| Road surface left after RANSAC | Publishes it as obstacles | False stops on crowned roads. Turn on the height gate |

> [!WARNING]
> If the transform from the LiDAR frame to `base_link` is missing, the node drops every scan without publishing a clear polygon. Check that the vehicle model is running when `/obstacles` stays silent.

## Running and testing

```bash
ros2 run nift_sensor lidar_node --ros-args -r __node:=lidar_node \
  --params-file $(ros2 pkg prefix nift_sensor)/share/nift_sensor/config/perception.yaml
ros2 topic echo /obstacles            # polygons in base_link, or empty ones
ros2 run rqt_robot_monitor rqt_robot_monitor   # Obstacle Detection status
```

With `publish_debug_clouds` on, add `/ground_points`, `/nonground_points`, `/front_points` and `/roi_visual` in RViz to see each stage. The ground cloud should cover the road, and the front cloud should hold only real objects inside the red box. Per-scan timings are logged at debug level (`--log-level debug`).

The package tests are linters only (flake8, pep257, copyright). The pipeline has no unit tests yet.

## Background

- [[Point Cloud Processing]] covers spinning LiDARs, `PointCloud2`, voxel grids, RANSAC, DBSCAN, convex hulls and rigid transforms.
- [[Coordinate Frames and TF2]] covers frames, the TF tree and static transforms.
