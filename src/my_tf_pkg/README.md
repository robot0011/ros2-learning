# my_tf_pkg

A 2D demo of **TF2 + URDF + RViz** in C++.

The goal of this package is to understand how ROS 2 stores the relationships
between coordinate frames, then visualize them as a robot in RViz.

## Frame tree

```text
world
└── odom                    (static TF)
    └── base_link           (dynamic TF, robot is moving)
        ├── laser_frame     (fixed joint from URDF)
        └── camera_frame    (fixed joint from URDF)
```

Who publishes what:

| Transform | Source | Type |
|---|---|---|
| `world -> odom` | `static_transform_publisher` | static, topic `/tf_static` |
| `odom -> base_link` | node `odom_broadcaster` (C++) | dynamic, topic `/tf` |
| `base_link -> laser_frame` | `robot_state_publisher` from URDF | fixed joint |
| `base_link -> camera_frame` | `robot_state_publisher` from URDF | fixed joint |

Why separate `world -> odom` from `odom -> base_link`?

- `odom` is a frame that is **continuous but can drift** (odometry),
- `world`/`map` is a **global frame that does not drift**,
- in Nav2 you will later have `map -> odom -> base_link`. Separating `odom`
  from the start makes this structure feel natural.

## Structure

```text
src/my_tf_pkg/
├── src/
│   ├── odom_broadcaster.cpp   # publish the dynamic TF odom -> base_link
│   └── tf_listener.cpp        # read the TF world -> laser_frame
├── urdf/
│   └── simple_robot.urdf      # body, laser, camera
├── rviz/
│   └── tf_demo.rviz           # Grid + TF + RobotModel, fixed frame world
├── launch/
│   └── tf_demo.launch.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Build

```bash
cd ~/ros2_ws
make build PKGS="my_tf_pkg"
source install/setup.bash
```

## Run

```bash
ros2 launch my_tf_pkg tf_demo.launch.py
```

What the launch file starts:

1. `static_transform_publisher` for `world -> odom`,
2. `robot_state_publisher`, which reads the URDF and publishes
   `/robot_description` plus the TF for fixed joints,
3. `odom_broadcaster` (the robot moves in a circle),
4. `tf_listener` (reads the TF and logs the position),
5. `rviz2` with the `tf_demo.rviz` config.

Launch parameters:

| Argument | Default | Meaning |
|---|---|---|
| `use_rviz` | `true` | whether to open RViz |
| `radius` | `1.0` | radius of the circular path (meters) |
| `angular_speed` | `0.5` | angular speed (rad/s) |
| `publish_rate` | `30.0` | frequency of the dynamic TF (Hz) |

Example without RViz (to check TF only):

```bash
ros2 launch my_tf_pkg tf_demo.launch.py use_rviz:=false
```

Faster robot:

```bash
ros2 launch my_tf_pkg tf_demo.launch.py radius:=2.0 angular_speed:=1.0
```

## What you see in RViz

- **Grid** on the XY plane,
- **TF** showing the axes and frame names: `world`, `odom`, `base_link`,
  `laser_frame`, `camera_frame`,
- **RobotModel** showing a blue body, a red laser, and a green camera,
- the robot moving in a circle; the `base_link` axes rotate along with the yaw.

If RobotModel does not appear:

1. check that **Fixed Frame** under Global Options is `world`,
2. check that **Description Topic** is `/robot_description`,
3. check that `ros2 topic echo /robot_description --once` returns data,
4. run `ros2 run tf2_tools view_frames` to inspect the tree.

## Verifying from the CLI

### Inspect a specific transform

```bash
ros2 run tf2_ros tf2_echo world laser_frame
```

The output contains translation and rotation and keeps updating.

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

### Inspect the whole tree

```bash
ros2 run tf2_tools view_frames
xdg-open frames_*.pdf
```

Or directly:

```bash
ros2 run tf2_tools view_frames --help
```

### Inspect the contents of the TF topics

```bash
ros2 topic echo /tf --once
ros2 topic echo /tf_static --once
```

- `/tf` = dynamic transforms, sent continuously,
- `/tf_static` = static transforms, sent once with the `transient_local` QoS
  so that new subscribers still receive them.

### Check the frequency

```bash
ros2 topic hz /tf
```

It should be around `publish_rate` (default 30 Hz).

## Key concepts

### Frames and transforms

TF answers the question:

> "Where is a given point/frame relative to another frame, and which way is it facing?"

A transform has:

- **translation** `(x, y, z)` in meters,
- **rotation** as a quaternion `(x, y, z, w)`,
- a **timestamp**,
- a **frame_id** (parent) and **child_frame_id** (child).

The direction reads: `parent -> child`.

```cpp
tf.header.frame_id = odom_frame_;   // parent
tf.child_frame_id = base_frame_;   // child
```

### Static vs dynamic

| | Static | Dynamic |
|---|---|---|
| Topic | `/tf_static` | `/tf` |
| Sent | once | continuously |
| QoS | `transient_local` | `volatile` |
| Example | sensor position on the robot body | robot position relative to odom |
| Tool | `static_transform_publisher` | `TransformBroadcaster` |

A static TF **does not mean it can never change**, but it is generally used for
things that really do not change (sensor mounting). If it changes often, use a
dynamic TF.

### Quaternions and yaw

A 2D rotation only needs one angle: **yaw** (rotation about the Z axis).

```cpp
tf2::Quaternion q;
q.setRPY(0.0, 0.0, yaw);  // roll, pitch, yaw in radians
```

TF stores rotation as a quaternion, not as yaw. To read it back:

```cpp
tf2::Quaternion q(r.x, r.y, r.z, r.w);
double roll, pitch, yaw;
tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
```

Why quaternions? Because they do not suffer from *gimbal lock* and are more
stable for 3D rotations.

### URDF

URDF describes a robot as:

```text
link  = rigid part (body, sensor, wheel)
joint = parent -> child relationship + origin + axis
```

Joint types:

| Joint | Meaning |
|---|---|
| `fixed` | does not move; the transform is published directly |
| `revolute` | rotates within limits |
| `continuous` | rotates without limits (wheels) |
| `prismatic` | slides linearly |

In this demo all joints are `fixed`, so `robot_state_publisher` can publish the
TF directly without needing `/joint_states`.

If you later add moving joints, add `joint_state_publisher` (or
`joint_state_publisher_gui`) so that the joint angles are populated.

### robot_state_publisher

Its job is to:

1. read the `robot_description` parameter (the URDF contents),
2. publish `/robot_description` for RViz,
3. turn the URDF + `/joint_states` into TF.

So URDF is **not** a replacement for TF. URDF describes the robot; TF is the
computed position of frames at a given time.

## Experiments

### 1. Change the frame the listener reads

The listener can be pointed at a different frame:

```bash
ros2 run my_tf_pkg tf_listener --ros-args \
  -p target_frame:=world -p source_frame:=camera_frame
```

Compare the result with `laser_frame`.

### 2. Bigger / faster robot

```bash
ros2 launch my_tf_pkg tf_demo.launch.py \
  radius:=3.0 angular_speed:=1.5 publish_rate:=50.0
```

Notice that:

- the path gets larger,

- the yaw changes faster,

- `ros2 topic hz /tf` reads higher.

### 3. Remove the static TF `world -> odom`

Run it manually without the launch file:

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id world --child-frame-id odom
```

If `world -> odom` is missing, then `world -> base_link` cannot be computed
either. TF needs an **unbroken chain of frames** from parent to child. This is
the most common cause of errors such as:

```text
Lookup would require extrapolation into the past
```

or

```text
"world" passed to lookupTransform argument target_frame does not exist
```

### 4. Inspect the transform timing

```bash
ros2 run tf2_ros tf2_echo world base_link
```

`tf2_echo` shows the latest transform. If a frame has never been published, the
tool will wait and print a warning.

## Common errors

| Symptom | Cause |
|---|---|
| RViz "No transform from [base_link] to [world]" | `world -> odom -> base_link` is incomplete |
| RobotModel is empty | `/robot_description` is missing / wrong topic |
| TF is visible but does not move | `odom_broadcaster` is not running |
| `tf2_echo` waits forever | wrong parent/child, or no publisher yet |
| Transform "extrapolation into the future" | timestamps are not in sync |

## WSL2 / WSLg notes

If RViz **appears briefly and then dies** with a log like this:

```text
RenderingAPIException: Invalid parentWindowHandle (wrong server or screen)
in GLXWindow::create
...
Unable to create the rendering window after 100 tries
```

the cause is not TF/URDF, but Qt picking the **Wayland** backend while
OGRE/RViz needs **X11 (GLX)**. This launch file already forces the RViz node to
use `QT_QPA_PLATFORM=xcb`, so it should work right away.

For other Qt tools (for example `rqt`), set it permanently in your shell:

```bash
echo 'export QT_QPA_PLATFORM=xcb' >> ~/.bashrc
source ~/.bashrc
```

Alternative when running things manually:

```bash
QT_QPA_PLATFORM=xcb ros2 launch my_tf_pkg tf_demo.launch.py
```

Check which backend Qt is using:

```bash
echo "$XDG_SESSION_TYPE / $WAYLAND_DISPLAY / $DISPLAY"
```

## Key parts of the code

Broadcaster:

```cpp
tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
...
tf_broadcaster_->sendTransform(tf);
```

Listener:

```cpp
tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, *this);
...
const auto tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
```

`tf2::TimePointZero` means "take the latest transform available".

## Next steps

1. **3D + quaternions**: add roll/pitch, a tilted camera.
2. **Moving joints**: a `continuous` wheel + `joint_state_publisher`.
3. **Odometry**: publish `nav_msgs/Odometry` from the same node.
4. **`map -> odom -> base_link`**: the TF structure used by Nav2.
5. **Real robot**: replace the URDF with a model from CAD / `xacro`.
