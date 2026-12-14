# my_lidar_pkg

A **LIDAR-style point cloud** pipeline in C++ (no physical LIDAR). The focus:
understanding the data flow from `sensor_msgs/PointCloud2` all the way to a
**list of obstacles**.

![LIDAR demo](https://cdn.jsdelivr.net/gh/robot0011/ros2-learning@main/src/my_lidar_pkg/docs/images/lidar_demo.gif)

*If the animation does not load, open [docs/images/lidar_demo.gif](docs/images/lidar_demo.gif) directly.*

*Top-down view: gray cylinders = solid objects (ground truth, static). Every ray is drawn — cyan rays end on an obstacle, dim gray rays end on the floor. Colored points = laser hits (colored by height `z`). Green boxes = obstacles from clustering/tracking (`world` frame, stable IDs). Yellow robot = pose of the moving sensor.*

Since there is no real sensor, one node generates a **synthetic LIDAR**, and its
behavior deliberately **mimics a real LIDAR**: 360 x 16 rays are fired from the
sensor, and only the **closest hit point** on each ray is kept. The consequences
are the same as with a real sensor:

- only surfaces that **face / are visible to** the sensor are detected;
- the back side of an object is **not** visible (occlusion);
- objects hidden behind other objects are **not** visible while occluded.

Default scene: **3 static solid tubes**, while the **robot moves in a circle**.
So only the sensor moves — the obstacles stay in place, and the laser only hits
visible surfaces. The third tube can be made to orbit with
`moving_obstacle:=true`; the robot can be stopped with
`robot_angular_speed:=0.0`.

The publisher also publishes `/robot1/scene`: transparent cylinders as
**ground truth** (the actual shape of the objects). This is not LIDAR data — it
is a reference so it is clear which objects are solid and which points are
laser hits.

The nodes also demonstrate **TF integration** (the cloud is published in the
sensor frame and processed in the robot frame) and the **namespace** `/robot1`.

## Data flow

```text
                 scene created in frame world (static)
                              │
        tf world -> laser_frame (robot moving in a circle)
                              ▼
pointcloud_publisher      /robot1/points          frame = laser_frame (laser data)
        │                 /robot1/scene           frame = world (solid objects, ground truth)
        │
        ▼
pointcloud_filter         tf laser_frame -> base_link
        │  1. VoxelGrid         -> reduce point density
        │  2. PassThrough z      -> drop points outside range
        │  3. RANSAC plane      -> remove the floor
        │  4. Euclidean cluster -> group obstacles
        ▼
   /robot1/points_filtered (PointXYZRGB, frame base_link)
   /robot1/obstacles       (MarkerArray bounding boxes)
        ▼
      RViz (Fixed Frame: world)
```

## Structure

```text
src/my_lidar_pkg/
├── src/
│   ├── pointcloud_publisher.cpp  # synthetic LIDAR -> /points
│   └── pointcloud_filter.cpp     # PCL pipeline -> /points_filtered, /obstacles
├── launch/
│   └── lidar_demo.launch.py
├── rviz/
│   └── lidar_demo.rviz
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Pipeline concepts

### Where do the points come from? — raycasting, not drawing objects

The publisher does not "draw" the entire tube surface. For every horizontal
(360) and vertical (16) angle pair, it fires a ray from the sensor origin and
computes the closest hit against the floor, walls (optional), and tubes. The
resulting point is `origin + direction * distance`, with a small range noise
added so it looks like sensor data.

Because each ray keeps only the **first hit**, surfaces facing away from the
sensor never enter the cloud. This is what makes the shape look like a real
LIDAR sweep rather than a full 3D model.

### Solid objects vs LIDAR data

The right analogy: **place solid objects in the world, then let the LIDAR hit
their surfaces and report the hit points.** That is exactly what the publisher
does. What needs to be distinguished:

| What you see in RViz | What it is |
|---|---|
| transparent gray cylinder | **solid object** (ground truth), static in the `world` frame |
| colored points | **LIDAR data**: only surfaces hit by rays |
| wireframe box + `#0` label | **processed output** of the filter, not an object |

So if the points cover only the side facing the sensor, that is correct. If they
appear to "rotate" as the robot circles the tube, what changes is **the visible
portion of the surface**, not the position of the tube. The tube center stays
fixed.

Key publisher parameters:

| Parameter | Default | Meaning |
|---|---|---|
| `h_samples` / `v_samples` | 360 / 16 | horizontal resolution / vertical layers (`1` = 2D LIDAR) |
| `min_range` / `max_range` | 0.15 / 8.0 | minimum range (dead zone) / maximum range |
| `min_pitch_deg` / `max_pitch_deg` | -15 / 15 | sensor vertical angle |
| `include_walls` | `false` | include the room's 4 walls |
| `moving_obstacle` | `false` | the third tube orbits |
| `show_scene` | `true` | publish the solid objects (ground truth) to `/scene` |

### 2D or 3D?

What separates them is not just "there is a vertical direction" but **the number
of layers**:

| | 2D LIDAR | 3D LIDAR |
|---|---|---|
| example | RPLIDAR, SICK TiM | Velodyne VLP-16, Ouster |
| rays | 1 horizontal plane | many vertical layers |
| data | a single ring of points | several stacked rings |
| object height | unknown | known (there is `z`) |
| use | navigation on flat floors | 3D SLAM, obstacle detection, mapping |

This node is **3D** by default: `360 x 16` rays, pitch -15°..+15° (= 5760 rays,
similar to a VLP-16). With `v_samples:=1` it becomes **2D**: a single horizontal
layer at pitch 0°, resulting in just one ring of points.

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py v_samples:=1
```

The difference also shows up in the pipeline: in 3D, RANSAC removes the floor
and PassThrough `z` limits the height. In 2D all points lie in a single plane,
the floor is not visible, and object height cannot be measured — the boxes end
up flat.

### 0. TF integration — why the cloud must be transformed

In the real world, a LIDAR driver **always** publishes data in its sensor frame
(`laser_frame`), not in `world`. The reason: the sensor does not know where it
is in the world; it only knows the distance to points around it.

So the flow is:

```text
LIDAR sends points relative to the sensor    -> frame laser_frame
pipeline needs coordinates relative to robot -> frame base_link
```

Transforms between frames are provided by TF (`/tf`, `/tf_static`). Here the TF
tree comes from `my_tf_pkg`:

```text
world ──(static)──> odom ──(dynamic 30 Hz)──> base_link ──(static)──> laser_frame
```

- `world -> odom` static,
- `odom -> base_link` dynamic: the robot moves in a circle of radius 1 m
  (0.5 rad/s); set `robot_angular_speed:=0.0` if you want the robot to stand still,
- `base_link -> laser_frame` static: the sensor is mounted on the robot.

The transform code is only a few lines:

```cpp
// Get the TF at the cloud's time. Ideally the publisher stamps the cloud with
// the SAME stamp as the TF used when building it (see the note below).
auto tf = tf_buffer_->lookupTransform(
  target_frame_, msg->header.frame_id, msg->header.stamp,
  tf2::durationFromSec(0.1));

sensor_msgs::msg::PointCloud2 out;
tf2::doTransform(*msg, out, tf);

// doTransform overwrites the header with the transform header. Use the stamp
// of the TF that was actually used — do not force the old cloud stamp, and do
// not use now(): a stamp newer than TF makes the next lookup fail.
out.header.stamp = tf.header.stamp;
out.header.frame_id = target_frame_;
```

ID tracking also uses the same stamp when looking up `base_link -> world`, so
object positions in `world` stay consistent with the cloud being processed.

> **Real trap:** the publisher used to stamp `now()` even though the raycast
> used the last TF, which was a few milliseconds old. As a result the cloud
> stamp was always slightly **ahead of** TF. The filter and RViz failed the
> lookup → boxes blinked and sometimes showed up in the wrong frame. The fix:
> cloud stamp = the TF stamp that was used (`tf.header.stamp`).

#### Proof that the data really is in the sensor frame

The cloud contains a **static** room in `world`. If the cloud is published in
`laser_frame`, then from the sensor's point of view that room appears to
**shift** as the robot moves. The cloud centroid in `laser_frame` becomes ≈ the
**negated robot position**:

```text
t=40.7 centroid laser_frame = (-0.313, +0.938) |centroid|=0.989   <- robot ~1 m from origin
t=43.7 centroid laser_frame = (-0.304, +1.016) |centroid|=1.060
```

If it were still in `world`, the centroid would always be ≈ 0 because the room
is symmetric. This is the fastest way to verify "which frame is my data in?".

In RViz (Fixed Frame `world`), the cloud will appear **static, attached to the
room**, while the robot model moves through it — as physics dictates, since the
room really is static.

### 1. VoxelGrid — reduce density

Splits space into small cubes (`voxel_size`) and represents each cube with a
single point. Effect: the point count drops sharply while the shape stays.

```text
before: 3445 points
after: ~1800 points (5 cm leaf)
```

In a real LIDAR (hundreds of thousands of points per second) this step is
**mandatory** to keep processing fast.

### 2. PassThrough — limit height

Discard points outside the `z_min .. z_max` range:

```text
z < 0.03  -> below the floor / noise
z > 2.0   -> ceiling / far away
```

### 3. RANSAC — remove the floor

Finds the **dominant plane** (`SACMODEL_PLANE`). The plane found is assumed to be
the floor, and its points are removed. The remainder = obstacles.

```text
obstacle points = all points EXCEPT the plane inliers
```

There are **two safeguards**, and the second one was a real bug:

1. If the plane normal is not close to the z axis (`|nz| < 0.8`), RANSAC found a
   **wall**, not the floor.
2. If the plane is horizontal but **its height is far from 0** (`|mean_z| > 0.15`),
   it is not the floor. This matters because **the top ring of a tube is
   horizontal too**: one tube ring (48 points) is a valid plane. Previously
   RANSAC picked that ring, removed it, and the tube was split in two → the
   cluster count moved back and forth 3↔4 and the box appeared to blink.

In the not-a-floor case, the fallback is `PassThrough z > 0.10`.

### 4. Euclidean clustering — group obstacles

Points that are close together (distance < `cluster_tolerance`) are grouped into
one object. The result is `std::vector<pcl::PointIndices>`, each element = one
obstacle.

Key parameters:

| Parameter | Meaning |
|---|---|
| `cluster_tolerance` | maximum distance between points in one object |
| `cluster_min_size` | minimum number of points to count as an object (removes noise) |
| `cluster_max_size` | maximum number of points (removes huge objects) |

### 5. Circle fit — find the object's true center

This is the part that keeps the box **from wobbling** while the robot rotates.

The LIDAR only sees the side of the tube facing the sensor. The centroid of that
"half tube" is always pulled toward the sensor — for a tube with a 30 cm radius
the bias can be **~25 cm**. If the box used the centroid, its center would
appear to orbit the real tube as the robot goes around.

The solution: for small/compact clusters, the points are fitted to a circle
(**Kasa** least-squares method). The fitted circle center is the true tube
center, and its diameter is used as the box size. For walls/long objects the fit
is rejected (radius or residual is implausible) and the pipeline falls back to a
plain AABB.

```text
visible-point centroid  : biased ~25 cm toward the sensor
circle-fit center       : off by ~1-2 cm from the true center
```

## Boxes vs points: two different things

This is what usually causes confusion in RViz:

| What you see | What it actually is |
|---|---|
| **Tube made of points** | raw LIDAR data. The tube = cylindrical surface. A LIDAR can only see **surfaces**, not the inside of an object |
| **Box (wireframe)** | **not an object**, not part of the scene. It is an annotation box computed from the points: center + size (for tubes, the center and diameter come from the circle fit) |
| **Labels `#0`, `#1`, `#2`** | object id. Proof that the id sticks to the object, not to cluster order |

So the box always **wraps** the tube because it is in fact built from those
points. If you turn the boxes off, you only see the raw LIDAR data:

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py --ros-args \
  -r __node:=pointcloud_filter -p show_boxes:=false
```

## Why the boxes do not flicker / shake

Several real bugs that showed up, and their fixes:

| Problem | Cause | Fix |
|---|---|---|
| Colors jump between objects | marker `id` = **cluster order**, and the order changes every frame | objects are tracked: `id` is assigned from the **center distance** to the previous track |
| Box disappears then reappears | each frame sent `DELETEALL` first | delete only the ids that are truly gone (`DELETE` per id), `lifetime = 0` |
| Box size pulses | `VoxelGrid` quantization (5 cm leaf) | box size is smoothed (EMA) |
| **All boxes flicker** | the cloud is stamped `now()`, a few ms **ahead of TF**. The TF lookup at that stamp fails → markers sometimes cannot be transformed by RViz | the cloud is stamped with the **TF stamp used by the raycast**, not `now()` |
| **Boxes move on their own** | the "half tube" centroid is biased ~25 cm toward the sensor; the AABB in `base_link` rotates with the robot | circle fit + markers published in the **`world`** frame + EMA |
| Box disappears when an object is occluded | the track was deleted immediately | `max_missed_frames = 50` (5 seconds), the id is reused when the object reappears |

Result (robot rotating at 0.5 rad/s, third tube actively moving):

```text
number of boxes     : 3 in every frame (sometimes 2 when one object is truly occluded)
id                  : only 0, 1, 2 across 60 frames
box center error    : ~1-2 cm on average for static tubes (previously ~30 cm)
box size            : ~0.50 m & ~0.60 m matching the actual diameter
TF warning / blink  : 0 extrapolation error
```

One thing that **may** change: if the moving tube occludes another tube, the box
of the hidden object can disappear for a moment. That is not a bug — the sensor
genuinely does not see it. Its id is preserved so it does not change color when
it reappears.

This id matching is really the **beginning of object tracking**: adding motion
prediction (a Kalman filter) later would build on exactly this foundation.

## Namespace & remapping

All nodes run in the `robot1` namespace, so topics are automatically prefixed:

```text
/robot1/points
/robot1/points_filtered
/robot1/obstacles
```

In the launch file, one argument is enough:

```python
Node(
    package='my_lidar_pkg',
    executable='pointcloud_filter',
    namespace='robot1',
    ...
)
```

This matters for **multi-robot** setups: a second robot only needs
`namespace='robot2'`, and `/robot2/points` will not clash with `/robot1/points`.

Remapping also works from the CLI, for example to run two filters at once with
different topic names:

```bash
ros2 run my_lidar_pkg pointcloud_filter --ros-args -r points:=/robot1/points_remapped
```

## Output

| Topic | Type | Frame | Contents |
|---|---|---|---|
| `/robot1/points` | `sensor_msgs/PointCloud2` | `laser_frame` | raw cloud from the synthetic LIDAR |
| `/robot1/points_filtered` | `sensor_msgs/PointCloud2` | `base_link` | obstacles, a different color per cluster |
| `/robot1/obstacles` | `visualization_msgs/MarkerArray` | `base_link` | wireframe bounding boxes + id label per obstacle |

All topics use **`rclcpp::SensorDataQoS()`** = `best_effort`, depth 5. That is
the standard QoS for sensor data: better to lose a few frames than to stall
while waiting.

## Build & run

```bash
cd ~/ros2_ws
make build PKGS="my_lidar_pkg"
source install/setup.bash
ros2 launch my_lidar_pkg lidar_demo.launch.py
```

This launch file automatically includes `my_tf_pkg/launch/tf_demo.launch.py`
(the `use_rviz:=false` variant) so that the TF tree
`world -> odom -> base_link -> laser_frame` is available. You do not need to run
the TF demo separately.

Without RViz:

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py use_rviz:=false
```

To stop the robot motion (sensor fixed in place):

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py robot_angular_speed:=0.0
```

## Test results

```text
topic                     : /robot1/points, /robot1/points_filtered, /robot1/obstacles
frame /robot1/points      : laser_frame
frame /robot1/points_filtered : base_link
frame /robot1/obstacles   : world (boxes do not rotate with the robot)
/robot1/points            : ~10 Hz
raw points                : ~3000 (5760 rays, the rest hit nothing)
after filtering           : ~220-340
clusters                  : 2-3 (3 = normal; 2 when one object is occluded)
markers /robot1/obstacles : ids 0/1/2 stay fixed (the moving tube keeps its id)
back-side tube points     : 0  (proof of occlusion like a real LIDAR)
TF warnings               : 0
```

Note: the cluster count may occasionally drop to 2. That is **not a bug** — the
moving tube sometimes hides a static tube from the sensor's viewpoint, exactly
like a real LIDAR. Object ids are preserved (the `max_missed_frames`
tolerance) so colors do not change just because something was briefly occluded.

## Try it yourself

```bash
# check the frequency (namespace!)
ros2 topic hz /robot1/points

# frame of the raw cloud vs the filtered result
ros2 topic echo /robot1/points --once --field header
ros2 topic echo /robot1/points_filtered --once --field header

# number of markers
ros2 topic echo /robot1/obstacles --once | grep -c "ns: obstacles"

# proof that the id sticks to the object (watch text #0 #1 #2 stay stable)
ros2 topic echo /robot1/obstacles --once | grep -E "^\s+text:|^\s+id:"

# watch the robot TF move
ros2 run tf2_ros tf2_echo world laser_frame
```

Change parameters through the launch file (example: looser clustering):

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py --ros-args \
  -r __node:=pointcloud_filter -p cluster_tolerance:=0.3
```

Or edit them directly in `launch/lidar_demo.launch.py`.

## Why this matters for the job description

The job description asks for "processing LIDAR point cloud data". The skills
practiced here are the core of that work:

| What is practiced | Where it is used on the job |
|---|---|
| `sensor_msgs/PointCloud2` | every LIDAR driver |
| VoxelGrid / PassThrough | standard preprocessing |
| RANSAC ground removal | separating floor from obstacles |
| Euclidean clustering | object/obstacle detection |
| **`tf2_sensor_msgs::doTransform`** | **sensor data always lives in the sensor frame** |
| **namespace** | **one system, many robots/sensors** |
| QoS `best_effort` | real-time sensor data |
| MarkerArray | visualizing results for other teams |

## Next steps

1. **rosbag2**: record `/robot1/points` + `/tf`, then replay while tuning
   parameters without running the simulator.
2. **Camera + cv_bridge**: project the point cloud onto an image.
3. **rosbridge + web dashboard**: show obstacle counts and a stream in the browser.
4. **Testing**: gtest for the clustering functions, launch_test for topics.

## Common errors

| Symptom | Cause |
|---|---|
| empty cloud / floor only | wrong `z_min`/`z_max`, or RANSAC removed everything |
| one giant cluster | `cluster_tolerance` too large |
| many small clusters | `cluster_min_size` too small |
| RViz error `No transform from [laser_frame]` | `my_tf_pkg` not running / wrong namespace |
| cloud not shown in RViz | header stamp 0 (an effect of `doTransform`) — restore the original stamp |
| **boxes flicker / colors jump** | `id` from cluster order + `DELETEALL` every frame + pulsing size |
| **cluster count fluctuates** | RANSAC removes a horizontal ring of an obstacle (treated as floor) — check the inlier `mean_z` |
| **RViz does not show up at all** | `launch_arguments` in `IncludeLaunchDescription` are **global**, so `use_rviz:=false` for the TF demo also disables our RViz — wrap the include in `GroupAction(scoped=True)` |
| all points pile up at the origin | the cloud is still in `world`, not `laser_frame` |
| `tf2_sensor_msgs has not been declared` | `doTransform` lives in the `tf2` namespace, not `tf2_sensor_msgs` |
| slow compile | PCL templates; the first build is genuinely heavy |
| `pcl_conversions` not found | `find_package(pcl_conversions REQUIRED)` is missing |
