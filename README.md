# ROS 2 C++ Learning Journey

This repository is my hands-on progress log while learning **ROS 2 with C++ (`rclcpp`)**.  
Instead of only following tutorials, I built small packages one concept at a time — each one focused on proving how something actually works.

Developed and tested on **ROS 2 Lyrical** (Linux/WSL). Most concepts also apply to Humble/Jazzy with minor API differences.

## Progress

| # | Package | What I practiced | Run |
|---|---|---|---|
| 1 | [`my_cpp_pkg`](src/my_cpp_pkg) | minimal publisher/subscriber nodes | `ros2 launch my_cpp_pkg chatter_launch.py` |
| 2 | [`my_interfaces`](src/my_interfaces) | custom `.msg`, `.srv`, `.action` definitions | used by other packages |
| 3 | [`my_topic_pkg`](src/my_topic_pkg) | custom message + QoS (reliable/best effort, depth, durability) | `ros2 launch my_topic_pkg topic_demo.launch.py` |
| 4 | [`my_service_pkg`](src/my_service_pkg) | custom service server/client | `ros2 launch my_service_pkg server_client.launch.py` |
| 5 | [`my_action_pkg`](src/my_action_pkg) | action goal / feedback / result / cancel | `ros2 launch my_action_pkg action_demo.launch.py` |
| 6 | [`my_dual_action_pkg`](src/my_dual_action_pkg) | two actions running in parallel | `ros2 launch my_dual_action_pkg dual_action_demo.launch.py` |
| 7 | [`my_timer_pkg`](src/my_timer_pkg) | timers, executors, callback groups | `ros2 launch my_timer_pkg timer_demo.launch.py` |
| 8 | [`my_tf_pkg`](src/my_tf_pkg) | TF2, URDF, `robot_state_publisher`, RViz | `ros2 launch my_tf_pkg tf_demo.launch.py` |
| 9 | [`my_composition_pkg`](src/my_composition_pkg) | component nodes, single vs multi-threaded executor | `ros2 launch my_composition_pkg executor_demo.launch.py` |
| 10 | [`my_lifecycle_pkg`](src/my_lifecycle_pkg) | managed lifecycle node states/transitions | `ros2 launch my_lifecycle_pkg lifecycle_demo.launch.py` |
| 11 | [`my_lidar_pkg`](src/my_lidar_pkg) | synthetic 3D LIDAR, PCL pipeline, TF, obstacle tracking | `ros2 launch my_lidar_pkg lidar_demo.launch.py` |
| 12 | [`my_gazebo_pkg`](src/my_gazebo_pkg) | Gazebo Sim + `ros_gz` bridge, diff-drive URDF, LiDAR + camera, in-GUI teleop, reset, obstacle safety guard | `make run` |
| 13 | [`my_slam_pkg`](src/my_slam_pkg) | 2D LiDAR SLAM with `slam_toolbox`, `map -> odom` TF, map saving | `make slam` |

## LIDAR demo (`my_lidar_pkg`)

The latest milestone: a **synthetic 3D LIDAR** (no physical sensor) built to understand how point cloud data actually behaves.

The publisher raycasts **360 x 16 beams** (-15°..+15° vertical FOV, VLP-16 style) into a world with solid cylinders, then publishes only the **closest hit per ray** in the sensor frame — just like a real LIDAR. That means only the visible surface is detected (occlusion is real).

![LIDAR demo](https://cdn.jsdelivr.net/gh/robot0011/ros2-learning@main/src/my_lidar_pkg/docs/images/lidar_demo.gif)

*If the animation does not load, open [`src/my_lidar_pkg/docs/images/lidar_demo.gif`](src/my_lidar_pkg/docs/images/lidar_demo.gif) directly.*

*Ground-truth cylinders stay still, the robot/sensor orbits, and every beam is drawn: rays that end on an obstacle are cyan, rays that end on the floor are dim gray. Colored wire boxes are tracked obstacle detections (stable IDs).*

### Pipeline

```text
pointcloud_publisher  -> /robot1/points           (PointCloud2, frame: laser_frame)
                        /robot1/scene            (ground-truth solid objects, frame: world)
        |
        v  tf: laser_frame -> base_link
pointcloud_filter
        1. VoxelGrid          downsample
        2. PassThrough (z)    range limit
        3. RANSAC plane       remove ground
        4. Euclidean cluster  group obstacles
        5. circle fit + EMA   stable center/size tracking in world frame
        |
        +-> /robot1/points_filtered  (colored by cluster, frame: base_link)
        +-> /robot1/obstacles        (MarkerArray wire boxes + IDs)
```

### Try it

```bash
# default: robot moves, obstacles stay still
ros2 launch my_lidar_pkg lidar_demo.launch.py

# 2D mode (single scan plane)
ros2 launch my_lidar_pkg lidar_demo.launch.py v_samples:=1

# make the 3rd obstacle orbit
ros2 launch my_lidar_pkg lidar_demo.launch.py moving_obstacle:=true

# stop the robot
ros2 launch my_lidar_pkg lidar_demo.launch.py robot_angular_speed:=0.0
```

More details (including real bugs I hit and how I measured/fixed them): [`src/my_lidar_pkg/README.md`](src/my_lidar_pkg/README.md).

## SLAM demo (`my_slam_pkg`)

2D LiDAR SLAM on top of the Gazebo playground: drive the robot with the Gazebo
Teleop panel and `slam_toolbox` builds the map live, publishing the
`map -> odom` transform on top of the simulated odometry.

![SLAM demo](https://cdn.jsdelivr.net/gh/robot0011/ros2-learning@main/src/my_slam_pkg/docs/images/slam_demo.gif)

*Live occupancy map built from `/scan`: grey = free, black = occupied, white = not seen yet. The robot circles the playground and `slam_toolbox` publishes the `map -> odom` correction.*

*If the animation does not load, open [`src/my_slam_pkg/docs/images/slam_demo.gif`](src/my_slam_pkg/docs/images/slam_demo.gif) directly.*

```bash
sudo apt install ros-lyrical-slam-toolbox ros-lyrical-nav2-map-server
make build PKGS="my_gazebo_pkg my_slam_pkg"
make slam          # Gazebo + slam_toolbox + RViz, fixed frame: map
make save-map      # -> src/my_slam_pkg/maps/playground.pgm + .yaml
```

Details, tuning and troubleshooting: [`src/my_slam_pkg/README.md`](src/my_slam_pkg/README.md).

## Build

**Prerequisites:** Linux + ROS 2 (Lyrical), `colcon`, `rosdep`, a C++17 compiler, PCL (`libpcl-dev`), RViz2.

```bash
git clone https://github.com/robot0011/ros2-learning.git
cd ros2-learning

# install ROS dependencies
sudo rosdep init   # once, if needed
rosdep update
rosdep install --from-paths src --ignore-src -r -y

# build
source /opt/ros/lyrical/setup.bash
make build
source install/setup.bash
```

Useful `make` targets:

| Command | Description |
|---|---|
| `make build` | build all packages |
| `make build PKGS="my_lidar_pkg"` | build selected packages |
| `make build BUILD_TYPE=Release` | build with optimizations |
| `make test` | run tests |
| `make list` | list workspace packages |
| `make run` | start the demo (default: Gazebo sim) |
| `make run PKG=my_lidar_pkg LAUNCH=lidar_demo.launch.py` | run another package |
| `make teleop` | keyboard teleop on `/cmd_vel` |
| `make reset` | respawn the robot in place (sim must be running) |
| `make slam` | Gazebo + SLAM (`slam_toolbox`) + RViz |
| `make save-map` | save the SLAM map into `src/my_slam_pkg/maps/` |
| `make clean` | remove `build/`, `install/`, `log/` |

## Notes

- `build/`, `install/`, and `log/` are generated and ignored by git.
- The packages are named `my_*` on purpose — this is a learning workspace, not a production library.
- The running LIDAR demo sets `QT_QPA_PLATFORM=xcb` for RViz on WSLg.

## License

[MIT](LICENSE)
