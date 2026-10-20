# lidar_node

> Turns each LiDAR scan into a few 2D obstacle outlines that the controller can reason about. Package: [[nift_sensor]]. Code: [`nift_sensor/lidar_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py)

## 1. Functionality

A LiDAR sees everything around the shuttle as a cloud of tens of thousands of 3D points, many times per second. The controller can't use that directly. It needs to know where the obstacles are, as simple shapes on the ground. `lidar_node` closes that gap. For every scan it removes the road, keeps the region in front of the shuttle, groups the remaining points into objects, and outlines each object as a 2D polygon. The trajectory controller's safety filters then slow down or stop for those polygons.

The general algorithms (voxel grid, RANSAC, DBSCAN, convex hull, rigid transforms) are explained in [[Point Cloud Processing]]. This page covers how the node puts them together.

## 2. Interfaces

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lidar_node-interfaces-dark.svg">
  <img alt="lidar_node turns scans into obstacle polygons for the controller" src="images/diagrams/lidar_node-interfaces-light.svg">
</picture>

<details>
<summary>All 8 inputs and outputs, with types and rates</summary>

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

</details>

The subscription keeps a queue of 2 scans, so a slow pipeline drops old scans instead of falling behind. The obstacle publisher keeps a queue of 50, enough for every polygon of one scan.

## 3. Design

### 3.1 The pipeline

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lidar_node-pipeline-dark.svg">
  <img alt="The nine steps of the pipeline, in four groups" src="images/diagrams/lidar_node-pipeline-light.svg">
</picture>

The whole pipeline runs inside the scan callback ([L261-L375](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L261-L375)). First it thins the cloud and removes the road. RANSAC runs in the tilted LiDAR frame, which is fine because it accepts a plane of any slope. Then it crops a box in front of the sensor and moves the points into `base_link`. An optional height gate drops low points that a single flat plane misses on crowned or sloped roads. Last, DBSCAN groups the points by x and y, too small or too large clusters are dropped, and each cluster is outlined as a convex hull and published.

<details>
<summary>The nine steps, with links to the code</summary>

1. **Voxel downsample.** Points are snapped to a grid of 5 cm cubes, and the first point in each cube is kept ([`voxel_downsample`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L67-L78)).
2. **Ground removal.** Open3D's RANSAC finds the largest plane and removes every point within 15 cm of it ([`ransac_ground_segmentation_o3d`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L81-L94)).
3. **ROI crop.** Only points inside a box from 0.3 m to 12 m ahead and 4 m to each side are kept ([L294-L304](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L294-L304)). The box is in the LiDAR frame, so it tilts with the sensor.
4. **Transform to `base_link`.** The full 3D transform from the URDF corrects for the sensor's 15° tilt, so it never depends on localization ([L320-L331](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L320-L331)).
5. **Height gate.** When `min_obstacle_height` is above 0, points lower than that above the ground are dropped. The height above the ground is z in `base_link` plus `base_link_height`. It is off by default ([L333-L340](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L333-L340)).
6. **Clustering.** DBSCAN on x and y only, in the flat vehicle frame ([`dbscan_2d_sklearn`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L97-L109)).
7. **Size filter.** Clusters outside `min_cluster_size` to `max_cluster_size` are discarded. A huge cluster is usually ground that leaked through.
8. **Outline.** Each cluster becomes a convex hull ([`convex_hull_2d_scipy`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L112-L124)). Hulls with fewer than `min_hull_points` corners are skipped. If Qhull fails, for example on points in a line, the raw points are used.
9. **Publish.** One `PolygonStamped` per hull on `/obstacles`, in `base_link`, with the scan's timestamp ([L346-L369](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L346-L369)).

</details>

Three checks can end a scan early, and each one ends it in a different way.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lidar_node-exits-dark.svg">
  <img alt="Three checks decide whether a scan publishes polygons, an empty polygon or nothing" src="images/diagrams/lidar_node-exits-light.svg">
</picture>

If the crop leaves fewer than `min_cluster_size` points, the node publishes the empty polygon. If the TF lookup fails, it drops the scan, logs a warning and publishes nothing. If no cluster survives the size filter and the hull check, it publishes the empty polygon too.

> [!NOTE]
> Ground removal comes before the crop on purpose. RANSAC needs a large patch of road to find the plane, and the crop box would hide most of it.

### 3.2 Correcting the tilt

```text
points in velodyne  →  R, t from lookup_transform  →  p' = R p + t  →  points in base_link
```

The node looks up the latest `base_link → velodyne` transform for every scan. [`apply_transform_3d`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L127-L145) turns its quaternion into a rotation matrix and applies rotation and translation to the whole array in one product. Only after that does the node drop z. Doing it the other way round would place obstacles at the sensor's height about 3% too close (see [[Point Cloud Processing]]).

### 3.3 The output contract

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lidar_node-contract-dark.svg">
  <img alt="Polygons that share a stamp form one scan, and an empty polygon clears them" src="images/diagrams/lidar_node-contract-light.svg">
</picture>

Every scan produces at least one message on `/obstacles`, unless the TF lookup fails. A scan with obstacles publishes one polygon per obstacle, all with the scan's timestamp. A scan with no obstacles publishes a single empty polygon ([`_publish_clear`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L377-L383)). The trajectory controller adds up the polygons that share a timestamp, replaces them all when a new timestamp arrives, and clears them on an empty polygon.

> [!IMPORTANT]
> A consumer must never keep an obstacle forever. Without the empty "clear" polygon, an obstacle that drove away would stay in the controller's memory and keep the shuttle stopped.

## 4. Configuration

The node declares every parameter with a code default ([L157-L184](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L157-L184)). [`config/perception.yaml`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/config/perception.yaml) overrides most of them for the real shuttle. The file is keyed by the node name `lidar_node`, so it applies only when the node runs under that name. The system launch in [[nift_bringup]] (published later) starts it that way. Started with a plain `ros2 run`, the node is called `LidarObstacleNode`, and the file is ignored unless the name is remapped as shown under Running and testing.

Each group of parameters acts on one stage of the pipeline.

<details>
<summary>All 16 parameters, grouped by stage</summary>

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

</details>

Lower `dbscan_min_points` and `min_cluster_size` values catch smaller objects, but they also let more stray points through as obstacles. A larger `dbscan_eps` merges nearby objects into one outline. Parameters are read once at startup, so a change needs a restart.

## 5. Failure modes and health

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="images/diagrams/lidar_node-health-dark.svg">
  <img alt="Diagnostics states of Obstacle Detection: waiting, OK and stale" src="images/diagrams/lidar_node-health-light.svg">
</picture>

The node reports its health through ROS diagnostics under the name `Obstacle Detection` ([L240-L259](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/ff3848a/nift_sensor/nift_sensor/lidar_node.py#L240-L259)). It warns with `Waiting for initial PointCloud data` until the first scan arrives. Then it reports OK with `Processing normal`. When no scan has arrived for more than 2 seconds, it reports the error `PointCloud STALE`. Each report also carries `Last Obstacle Count`.

| Problem | What the node does | What you see |
|---|---|---|
| No scans | Nothing to process | Diagnostics go to ERROR after 2 s. `/obstacles` is silent |
| TF `base_link → velodyne` missing | Drops every scan and logs a warning | `/obstacles` is silent, even though the debug clouds still update |
| Scan with nothing in the crop box | Publishes one empty polygon | Consumers clear their obstacles |
| Road surface left after RANSAC | Publishes it as obstacles | False stops on crowned roads. Turn on the height gate |

> [!WARNING]
> If the transform from the LiDAR frame to `base_link` is missing, the node drops every scan without publishing a clear polygon. Check that the vehicle model is running when `/obstacles` stays silent.

## 6. Running and testing

```bash
ros2 run nift_sensor lidar_node --ros-args -r __node:=lidar_node \
  --params-file $(ros2 pkg prefix nift_sensor)/share/nift_sensor/config/perception.yaml
ros2 topic echo /obstacles            # polygons in base_link, or empty ones
ros2 run rqt_robot_monitor rqt_robot_monitor   # Obstacle Detection status
```

With `publish_debug_clouds` on, add `/ground_points`, `/nonground_points`, `/front_points` and `/roi_visual` in RViz to see each stage. The ground cloud should cover the road, and the front cloud should hold only real objects inside the red box. Per-scan timings are logged at debug level (`--log-level debug`).

The package tests are linters only (flake8, pep257, copyright). The pipeline has no unit tests yet.

## 7. Background

- [[Point Cloud Processing]] covers spinning LiDARs, `PointCloud2`, voxel grids, RANSAC, DBSCAN, convex hulls and rigid transforms.
- [[Coordinate Frames and TF2]] covers frames, the TF tree and static transforms.
