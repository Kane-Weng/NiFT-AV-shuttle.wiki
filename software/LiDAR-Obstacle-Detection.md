# LiDAR Obstacle Detection

> How the shuttle turns each LiDAR scan into a few 2D obstacle outlines that the controller can reason about. Layer: Software. Code: [`nift_sensor/lidar_node.py`](https://github.com/Kane-Weng/NiFT-AV-shuttle/blob/main/nift_sensor/nift_sensor/lidar_node.py)

## Functionality

A LiDAR sees everything around the shuttle as a cloud of tens of thousands of 3D points, many times per second. The controller can't use that directly. It needs to know where the obstacles are, as simple shapes on the ground. `lidar_node` closes that gap. For every scan it removes the road, keeps the region in front of the shuttle, groups the remaining points into objects, and outlines each object as a 2D polygon. The trajectory controller's safety filters then slow down or stop for those polygons.

## Concepts

<details>
<summary><b>How a spinning LiDAR works</b></summary>

A LiDAR measures distance with light. It fires a short laser pulse and times how long the reflection takes to come back. Half that time, multiplied by the speed of light, is the distance to the surface that reflected it. A spinning LiDAR mounts a column of these lasers on a rotating head. Each laser sweeps a ring around the sensor, and one full turn gives a complete 360° scan. Every reflection becomes a point with an x, y and z position relative to the sensor, often with an intensity value too.

</details>

<details>
<summary><b>Point clouds in ROS 2</b></summary>

ROS 2 carries point clouds as `sensor_msgs/PointCloud2` messages. The message is a packed binary buffer plus a description of its fields, such as `x`, `y`, `z` and `intensity`. This keeps large clouds cheap to send. The helper `sensor_msgs_py.point_cloud2` unpacks the buffer into numbers that NumPy can process. Every cloud carries a frame ID, which names the coordinate frame its points are measured in, and a timestamp.

</details>

<details>
<summary><b>Voxel grid downsampling</b></summary>

A voxel is a small cube in 3D space, like a pixel with depth. Voxel downsampling divides space into a grid of equal cubes and keeps one point per occupied cube. Dense areas lose most of their points, and sparse areas keep theirs. The shape of the scene survives, while the number of points drops a lot. Every later step then runs on far fewer points.

</details>

<details>
<summary><b>RANSAC plane fitting</b></summary>

RANSAC (random sample consensus) fits a model to data that contains many outliers. To find the ground plane, it repeats a simple loop.

1. Pick 3 random points and compute the plane $ax + by + cz + d = 0$ through them.
2. Count the inliers, the points closer to that plane than a distance threshold.
3. Keep the plane with the most inliers so far.

After a fixed number of tries, the best plane is taken as the road. Its inliers are the ground points, and everything else is a possible obstacle. The method works because the road is usually the largest flat surface in the scan, so random samples from it win.

The number of tries sets how likely RANSAC is to find the ground. If a fraction $w$ of the points lie on the ground, one random sample of 3 points hits only ground with probability $w^3$. To succeed with probability $p$, RANSAC needs about

$$
N = \frac{\log(1 - p)}{\log(1 - w^3)}
$$

tries. With half the points on the ground ($w = 0.5$) and $p = 0.99$, that is about 35 tries.

</details>

<details>
<summary><b>DBSCAN clustering</b></summary>

DBSCAN (density-based spatial clustering of applications with noise) groups points that sit close together. It has two parameters, a radius `eps` and a count `min_points`. A point with at least `min_points` points within `eps` of it (itself included) is a core point. Core points that are within `eps` of each other join the same cluster, and points near a core point join its cluster too. Points that belong to no cluster are labeled noise and dropped.

Unlike k-means, DBSCAN doesn't need to know the number of clusters in advance. It also handles clusters of any shape, which suits obstacles like people, cones and parked cars.

</details>

<details>
<summary><b>Convex hull</b></summary>

The convex hull of a set of points is the smallest convex polygon that contains all of them. Picture a rubber band stretched around the points and released. The hull is a compact way to describe an obstacle's footprint. It is never smaller than the real object, which is the safe side for a vehicle. SciPy computes it with the Qhull library and returns the corner points in order around the outline.

</details>

<details>
<summary><b>Rigid transforms and sensor tilt</b></summary>

A rigid transform moves points from one coordinate frame to another with a rotation and a translation, $\mathbf{p}' = R\,\mathbf{p} + \mathbf{t}$. The rotation is often stored as a quaternion and converted to the 3×3 matrix $R$ when needed.

The LiDAR on the shuttle is tilted down by 15°. In the sensor's own frame, the ground is therefore a sloped plane. Simply dropping the z coordinate in that frame would shorten forward distances. Applying the full 3D rotation into the vehicle frame first makes the xy-plane truly horizontal, so the 2D outlines have the right size and position.

</details>

## Design

### The pipeline

```mermaid
flowchart LR
    scan["/scan<br/>PointCloud2"] --> voxel["Voxel<br/>downsample"]
    voxel --> ransac["RANSAC<br/>ground removal"]
    ransac --> roi["ROI crop"]
    roi --> tf["Transform to<br/>base_link"]
    tf --> gate["Height gate<br/>(optional)"]
    gate --> dbscan["DBSCAN<br/>in 2D"]
    dbscan --> hull["Convex hull<br/>per cluster"]
    hull --> obs["/obstacles<br/>PolygonStamped"]
```

Each scan runs through these steps in order.

1. **Voxel downsample.** Points are snapped to a grid of 5 cm cubes, and the first point in each cube is kept.
2. **Ground removal.** Open3D's RANSAC finds the largest plane and removes every point within 15 cm of it.
3. **ROI crop.** Only points inside a box in front of the sensor are kept, from 0.3 m to 12 m ahead and 4 m to each side.
4. **Transform to `base_link`.** The remaining points are rotated and moved into the vehicle frame with the full 3D transform, which corrects for the sensor's tilt. The transform comes from the shuttle's URDF, so it never depends on localization.
5. **Height gate.** When `min_obstacle_height` is above 0, points lower than that height above the ground are dropped. This catches road surface that a single flat plane misses on crowned or sloped roads. It is off by default.
6. **Clustering.** DBSCAN groups the points by their x and y position only, in the flat vehicle frame.
7. **Size filter.** Clusters with fewer than `min_cluster_size` points or more than `max_cluster_size` points are discarded. A huge cluster is usually ground that leaked through.
8. **Outline.** Each remaining cluster becomes a convex hull. Hulls with fewer than 3 corners are skipped.
9. **Publish.** Each hull is published as its own `PolygonStamped` on `/obstacles`, in `base_link`, with the scan's timestamp.

### The output contract

Every scan the node processes produces at least one message on `/obstacles`. A scan with obstacles publishes one polygon per obstacle, all with the scan's timestamp. A scan with no obstacles publishes a single empty polygon. The trajectory controller adds up the polygons that share a timestamp, replaces them all when a new timestamp arrives, and clears them on an empty polygon.

> [!IMPORTANT]
> A consumer must never keep an obstacle forever. Without the empty "clear" polygon, an obstacle that drove away would stay in the controller's memory and keep the shuttle stopped.

### Parameters

The values come from `config/perception.yaml`.

| Parameter | Value | Effect |
|---|---|---|
| `voxel_size` | 0.05 m | Size of the downsampling cubes |
| `ransac_distance_threshold` | 0.15 m | Points this close to the ground plane count as ground |
| `ransac_max_iterations` | 120 | RANSAC tries per scan |
| `roi.min_x` / `roi.max_x` | 0.3 / 12.0 m | Forward range of the crop box |
| `roi.min_y` / `roi.max_y` | −4.0 / 4.0 m | Side range of the crop box |
| `roi.min_z` / `roi.max_z` | −1.5 / 2.0 m | Height range of the crop box, in the sensor frame |
| `dbscan_eps` | 0.6 m | DBSCAN neighbourhood radius |
| `dbscan_min_points` | 3 | Points needed to form a cluster core |
| `min_cluster_size` / `max_cluster_size` | 3 / 5000 | Allowed cluster sizes |
| `min_hull_points` | 3 | Fewest corners for a valid outline |
| `min_obstacle_height` | 0.0 m | Height gate threshold, 0 turns it off |

Lower `dbscan_min_points` and `min_cluster_size` values catch smaller objects, but they also let more stray points through as obstacles. A larger `dbscan_eps` merges nearby objects into one outline.

### Debugging and health

With `publish_debug_clouds` on, the node also publishes the intermediate clouds for RViz.

| Topic | Contents |
|---|---|
| `/ground_points` | Points removed as ground |
| `/nonground_points` | Points left after ground removal |
| `/front_points` | Points inside the crop box |
| `/roi_visual` | A red wireframe box that shows the crop box |

The node reports its health through ROS diagnostics. It warns while it waits for the first scan, and it reports an error when no scan has arrived for more than 2 seconds.

> [!WARNING]
> If the transform from the LiDAR frame to `base_link` is missing, the node drops every scan and logs a warning. Check that the vehicle model is running when `/obstacles` stays silent.

## References

- M. A. Fischler and R. C. Bolles, "Random Sample Consensus," *Communications of the ACM*, 1981.
- M. Ester, H.-P. Kriegel, J. Sander and X. Xu, "A Density-Based Algorithm for Discovering Clusters in Large Spatial Databases with Noise," *KDD*, 1996.
- Open3D plane segmentation: https://www.open3d.org/docs/release/tutorial/geometry/pointcloud.html
- scikit-learn DBSCAN: https://scikit-learn.org/stable/modules/clustering.html#dbscan
- SciPy `ConvexHull`: https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.ConvexHull.html
