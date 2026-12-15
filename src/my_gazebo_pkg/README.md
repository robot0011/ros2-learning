# my_gazebo_pkg

Minimal **Gazebo Sim (gz sim) + ROS 2** simulation: a diff-drive robot with a 2D LiDAR and a camera, bridged to ROS 2. This is the starting point for the next step of the learning workspace (camera + LiDAR + OpenCV + SLAM).

## What it includes

- `urdf/diff_drive.urdf.xacro` — simple diff-drive robot (base, 2 wheels, caster, LiDAR, camera)
- `worlds/playground.sdf` — small walled world with obstacles
- `config/ros_gz_bridge.yaml` — ROS <-> Gazebo topic bridge
- `launch/sim.launch.py` — launches Gazebo, spawns the robot, starts the bridge and RViz
- `src/cmd_vel_guard.cpp` — safety gate: stops before an obstacle so the wheels do not spin against a wall
- `scripts/reset_on_key.py` — respawns the robot when `r` is pressed in Gazebo

## Topics (ROS 2)

| Topic | Type | Direction |
|---|---|---|
| `/cmd_vel_raw` | `geometry_msgs/msg/Twist` | Gazebo -> ROS (teleop input) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS -> Gazebo (`cmd_vel_guard` output) |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo -> ROS |
| `/tf` | `tf2_msgs/msg/TFMessage` | Gazebo -> ROS |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo -> ROS |
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo -> ROS |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo -> ROS |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo -> ROS |
| `/keyboard/keypress` | `std_msgs/msg/Int32` | Gazebo -> ROS (used by `r` reset) |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo -> ROS |

## Prerequisites

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge \
                 ros-lyrical-robot-state-publisher ros-lyrical-xacro
```

## Run

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-select my_gazebo_pkg
source install/setup.bash
ros2 launch my_gazebo_pkg sim.launch.py
```

Or from the workspace root, without sourcing anything:

```bash
make run                     # same as the launch above
make run ARGS="use_rviz:=false"
make reset                   # respawn the robot in place (sim must be running)
```

### Drive from inside Gazebo (no extra terminal)

The world loads the Gazebo **Teleop** GUI plugin, publishing to `/cmd_vel_raw`.
Click the Gazebo 3D view (or the Teleop panel) and use the arrow keys /
on-screen pad. This is the easiest way to drive while watching the robot — no
terminal focus needed.

To keep the robot in view: Entity Tree → right-click `diffbot` → **Follow**.

### Reset when the robot gets stuck

Press **`r`** anywhere in the Gazebo window. The robot is removed and spawned
again at the origin, so pose, odometry and TF all restart from zero — the
Gazebo window, RViz and the bridges keep running (no restart, ~0.2 s).

Under the hood the `KeyPublisher` GUI plugin forwards keystrokes to
`/keyboard/keypress`, and `scripts/reset_on_key.py` calls the Gazebo
remove/create services. The same reset is available as a service:

```bash
make reset                                   # from the workspace root
ros2 service call /reset_robot std_srvs/srv/Trigger "{}"
```

Note: the Gazebo window must have focus, just like for the Teleop pad.

### Drive from ROS 2 (terminal)

```bash
make teleop        # teleop_twist_keyboard, remapped to /cmd_vel_raw
```

or a quick circular motion without keyboard:

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.5}}"
```

Publish to `/cmd_vel_raw`, not `/cmd_vel`: the raw topic goes through the safety
guard. Publishing straight to `/cmd_vel` bypasses it (useful for tests, but you
lose the wall protection).

### Safety guard (`cmd_vel_guard`)

The Gazebo diff-drive plugin controls wheel **velocity**. If you hold forward
while the robot is against a wall, the wheels keep spinning in place: wheel
odometry runs away by several metres and drags the SLAM map with it.

`cmd_vel_guard` sits between teleop and the robot:

```text
Teleop --/cmd_vel_raw--> cmd_vel_guard --/cmd_vel--> Gazebo diff drive
                               ^
                            /scan (front sector)
```

Forward motion is dropped when an obstacle is closer than `stop_distance`
(default `0.45 m`) in a +/-34 degree front sector; it clears again above
`clear_distance` (default `0.60 m`, hysteresis). Turning and reversing always
work, so you can back out of a corner. Once `/scan` is up, this also means the
robot stops before hitting the walls in the playground.

The plugin also ramps speed instead of applying it instantly
(`max_linear_acceleration: 0.5`, `max_angular_acceleration: 1.2` in the URDF),
which keeps the front caster on the floor. Without it the robot "wheelies" on
every start and the tilted LiDAR produces garbage scans.

WSLg note: the launch sets `QT_QPA_PLATFORM=xcb`. If the Gazebo GUI is unstable on WSL, run headless and keep RViz:

```bash
gz sim -s -r $(ros2 pkg prefix my_gazebo_pkg)/share/my_gazebo_pkg/worlds/playground.sdf
# then launch the rest (robot_state_publisher, spawn, bridge, rviz) separately
```

## Next steps

- Add an OpenCV node (`cv_bridge`) subscribing to `/camera/image_raw`
- Run SLAM (RTAB-Map for camera+LiDAR, or slam_toolbox for 2D LiDAR)
- Fuse sensors for navigation
