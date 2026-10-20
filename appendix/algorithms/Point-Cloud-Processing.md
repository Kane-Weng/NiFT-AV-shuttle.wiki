# Point Cloud Processing

> How a 3D LiDAR scan becomes a few simple obstacle shapes, step by step. Used by: [[lidar_node]]

A LiDAR sees everything around a vehicle as a cloud of tens of thousands of 3D points, many times per second. A controller can't use that directly. It needs to know where the obstacles are, as simple shapes on the ground. The usual way there is a short chain of classic algorithms. Each one makes the cloud smaller or more meaningful, and each is explained below.

```mermaid
flowchart LR
    scan["Raw scan<br/>~100k points"] --> voxel["Voxel grid<br/>fewer points"]
    voxel --> ransac["RANSAC<br/>remove the ground"]
    ransac --> tf["Rigid transform<br/>into the vehicle frame"]
    tf --> dbscan["DBSCAN<br/>group into objects"]
    dbscan --> hull["Convex hull<br/>outline each object"]
    hull --> out["A few 2D polygons"]
```

## Concepts

<details>
<summary><b>How a spinning LiDAR works</b></summary>

A LiDAR measures distance with light. It fires a short laser pulse and times how long the reflection takes to come back. Half that time, multiplied by the speed of light, is the distance to the surface that reflected it.

```mermaid
sequenceDiagram
    participant L as Laser
    participant S as Surface
    participant D as Detector
    Note over L: t = 0, fire a pulse
    L->>S: light travels out
    S->>D: reflection travels back
    Note over D: t = Δt, pulse received
    Note over L,D: range = c · Δt / 2
```

$$
r = \frac{c\,\Delta t}{2}
$$

The light covers the distance twice, out and back, which is where the factor of 2 comes from. A surface 10 m away returns the pulse after about 67 ns.

A spinning LiDAR mounts a column of these lasers on a rotating head. Each laser points at a different vertical angle and sweeps a ring around the sensor. One full turn gives a complete 360° scan, typically 10 times per second. Every reflection becomes a point with an x, y and z position relative to the sensor, often with an intensity value too. The rings get further apart with distance, so far objects get fewer points than near ones.

</details>

<details>
<summary><b>Point clouds in ROS 2</b></summary>

ROS 2 carries point clouds as `sensor_msgs/PointCloud2` messages. The message is a packed binary buffer plus a description of its fields, such as `x`, `y`, `z` and `intensity`. This keeps large clouds cheap to send. Every cloud also carries a frame ID, which names the coordinate frame its points are measured in, and a timestamp.

A typical layout for one point looks like this. Each point takes `point_step` bytes, and the buffer holds the points one after another.

| Field | Offset (bytes) | Type |
|---|---|---|
| `x` | 0 | float32 |
| `y` | 4 | float32 |
| `z` | 8 | float32 |
| `intensity` | 12 | float32 |

```mermaid
flowchart LR
    msg["PointCloud2<br/>header, fields, data"] -->|"read_points(x, y, z)"| arr["NumPy array<br/>N × 3"]
    arr --> algo["Vectorized maths<br/>on all points at once"]
```

The helper `sensor_msgs_py.point_cloud2` unpacks the buffer into numbers that NumPy can process. From then on, each step works on the whole array at once instead of looping over points in Python.

</details>

<details>
<summary><b>Voxel grid downsampling</b></summary>

A voxel is a small cube in 3D space, like a pixel with depth. Voxel downsampling divides space into a grid of equal cubes and keeps one point per occupied cube. Dense areas lose most of their points, and sparse areas keep theirs. The shape of the scene survives, while the number of points drops a lot. Every later step then runs on far fewer points.

Each point $\mathbf{p}$ gets the integer index of its cube, for a cube size $s$.

$$
\mathbf{i} = \left\lfloor \frac{\mathbf{p}}{s} \right\rfloor
$$

Points with the same index share a cube. Keeping the first point of each unique index is the fastest variant. Other variants keep the average of the points in each cube, which is smoother but costs more.

```text
 cube size s                     after downsampling
 +-----+-----+-----+             +-----+-----+-----+
 | ••• | •   |     |             | •   | •   |     |
 | ••  |     |     |     -->     |     |     |     |
 +-----+-----+-----+             +-----+-----+-----+
 | •   | ••••| •   |             | •   | •   | •   |
 |     | ••••|     |             |     |     |     |
 +-----+-----+-----+             +-----+-----+-----+
   12 points                       5 points, same outline
```

</details>

<details>
<summary><b>RANSAC plane fitting</b></summary>

RANSAC (random sample consensus) fits a model to data that contains many outliers. To find the ground plane, it repeats a simple loop.

```mermaid
flowchart TD
    start(["Start, best = none"]) --> pick["Pick 3 random points"]
    pick --> plane["Plane through them<br/>ax + by + cz + d = 0"]
    plane --> count["Count inliers<br/>(closer than the threshold)"]
    count --> better{"More inliers<br/>than best?"}
    better -->|yes| keep["best = this plane"]
    better -->|no| more
    keep --> more{"Tries left?"}
    more -->|yes| pick
    more -->|no| done(["Best plane = ground<br/>its inliers = ground points"])
```

1. Pick 3 random points and compute the plane $ax + by + cz + d = 0$ through them.
2. Count the inliers, the points closer to that plane than a distance threshold.
3. Keep the plane with the most inliers so far.

After a fixed number of tries, the best plane is taken as the road. Its inliers are the ground points, and everything else is a possible obstacle. The method works because the road is usually the largest flat surface in the scan, so random samples from it win. RANSAC finds a plane of any orientation, so a tilted sensor doesn't confuse it.

The number of tries sets how likely RANSAC is to find the ground. If a fraction $w$ of the points lie on the ground, one random sample of 3 points hits only ground with probability $w^3$. To succeed with probability $p$, RANSAC needs about

$$
N = \frac{\log(1 - p)}{\log(1 - w^3)}
$$

tries. With half the points on the ground ($w = 0.5$) and $p = 0.99$, that is about 35 tries.

> [!NOTE]
> A single plane is only an approximation. Real roads are crowned (higher in the middle) or sloped. Points of road surface that sit further from the plane than the threshold survive as false obstacles. A common fix is a second check on height above the ground.

</details>

<details>
<summary><b>DBSCAN clustering</b></summary>

DBSCAN (density-based spatial clustering of applications with noise) groups points that sit close together. It has two parameters, a radius `eps` and a count `min_points`. Every point falls into one of three roles.

```mermaid
flowchart TD
    p["A point"] --> n{"At least min_points points<br/>within eps, itself included?"}
    n -->|yes| core["Core point<br/>seeds or extends a cluster"]
    n -->|no| near{"Within eps of<br/>a core point?"}
    near -->|yes| border["Border point<br/>joins that core's cluster"]
    near -->|no| noise["Noise<br/>dropped"]
```

Core points that are within `eps` of each other join the same cluster, so a cluster grows outward from core to core. Border points join the cluster of a nearby core point, but don't extend it. Points that belong to no cluster are labeled noise and dropped.

Unlike k-means, DBSCAN doesn't need to know the number of clusters in advance. It also handles clusters of any shape, which suits obstacles like people, cones and parked cars.

The two parameters trade off against each other. A larger `eps` merges nearby objects into one cluster. A smaller `min_points` finds smaller objects, but also turns stray points into clusters.

</details>

<details>
<summary><b>Convex hull</b></summary>

The convex hull of a set of points is the smallest convex polygon that contains all of them. Picture a rubber band stretched around the points and released.

```text
        *-----------*                * = hull corner
       /   .    .    \               . = point inside
      /  .    .   .   \
     *    .  .     .   *
      \     .   .     /
       *-------------*
```

The hull is a compact way to describe an obstacle's footprint. A cluster of hundreds of points becomes a polygon with a handful of corners. It is never smaller than the real object, which is the safe side for a vehicle. It can be larger, for example an L-shaped object gets its inner corner filled in.

SciPy computes it with the Qhull library and returns the corner points in order around the outline. A hull needs at least 3 points that don't lie on one line. For fewer points, or points in a line, there is no polygon.

</details>

<details>
<summary><b>Rigid transforms and sensor tilt</b></summary>

A rigid transform moves points from one coordinate frame to another with a rotation and a translation, $\mathbf{p}' = R\,\mathbf{p} + \mathbf{t}$. The rotation is often stored as a quaternion $(x, y, z, w)$ and converted to the 3×3 matrix $R$ when needed.

$$
R = \begin{bmatrix}
1 - 2(y^2 + z^2) & 2(xy - wz) & 2(xz + wy) \\
2(xy + wz) & 1 - 2(x^2 + z^2) & 2(yz - wx) \\
2(xz - wy) & 2(yz + wx) & 1 - 2(x^2 + y^2)
\end{bmatrix}
$$

With all points stacked in an $N \times 3$ array $P$, the whole cloud moves in one matrix product, $P' = P R^\top + \mathbf{t}^\top$.

A sensor that is tilted down sees the ground as a sloped plane in its own frame. Dropping the z coordinate in that frame gives wrong 2D positions.

```mermaid
flowchart LR
    s["Points in the<br/>tilted sensor frame"] -->|"full 3D R and t"| v["Points in the<br/>level vehicle frame"]
    v -->|"drop z"| flat["Correct 2D footprint"]
    s -.->|"drop z directly"| wrong["Distances too short"]
```

For example, take a sensor tilted 15° down and a point 10 m straight ahead at the sensor's height. In the tilted frame it sits at $x = 10\cos 15^\circ = 9.66$ m. Dropping z there would place it 34 cm too close. Applying the full 3D rotation into the vehicle frame first makes the xy-plane truly horizontal, so the 2D outlines have the right size and position. See [[Coordinate Frames and TF2]] for frames and transforms in general.

</details>

## In our stack

[[lidar_node]] runs this whole chain on every scan, in the order voxel grid, RANSAC, a crop box, rigid transform, an optional height gate, DBSCAN and convex hull. A few of its choices are worth knowing.

- The voxel grid keeps the first point per cube, with NumPy, for speed.
- RANSAC runs in Open3D, in the tilted LiDAR frame, before the crop.
- The transform into `base_link` comes from the vehicle model, so it never depends on localization.
- DBSCAN (scikit-learn) clusters in 2D only, on the x and y of the level vehicle frame.
- Each hull (SciPy) is published as its own polygon in `base_link`.

The values and the reasons for them are on the [[lidar_node]] page.

## References

- M. A. Fischler and R. C. Bolles, "Random Sample Consensus," *Communications of the ACM*, 1981.
- M. Ester, H.-P. Kriegel, J. Sander and X. Xu, "A Density-Based Algorithm for Discovering Clusters in Large Spatial Databases with Noise," *KDD*, 1996.
- C. B. Barber, D. P. Dobkin and H. Huhdanpaa, "The Quickhull Algorithm for Convex Hulls," *ACM Transactions on Mathematical Software*, 1996.
- Open3D plane segmentation: https://www.open3d.org/docs/release/tutorial/geometry/pointcloud.html
- scikit-learn DBSCAN: https://scikit-learn.org/stable/modules/clustering.html#dbscan
- SciPy `ConvexHull`: https://docs.scipy.org/doc/scipy/reference/generated/scipy.spatial.ConvexHull.html
- `sensor_msgs/PointCloud2` message definition: https://docs.ros2.org/latest/api/sensor_msgs/msg/PointCloud2.html
