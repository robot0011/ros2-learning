# my_slam_pkg

2D **LiDAR SLAM** for the diffbot simulation, using
[`slam_toolbox`](https://github.com/SteveMacenski/slam_toolbox) (online async).

It builds a `map` from the `/scan` topic while you drive around the playground,
and publishes the `map -> odom` transform that closes the TF tree:

```text
map -> odom -> base_footprint -> base_link -> lidar_link / camera_link ...
```

![2D LiDAR SLAM demo](https://cdn.jsdelivr.net/gh/robot0011/ros2-learning@main/src/my_slam_pkg/docs/images/slam_demo.gif)

*Live map while the robot circles the playground: grey = free, black = occupied, white = not seen yet, red = current `/scan`, blue triangle = robot, blue line = travelled path.*

*If the animation does not load, open [docs/images/slam_demo.gif](docs/images/slam_demo.gif) directly.*

## What it includes

- `config/mapper_params_online_async.yaml` — slam_toolbox parameters tuned for the small playground
- `launch/slam.launch.py` — simulation (`my_gazebo_pkg`) + slam_toolbox + SLAM RViz layout
- `rviz/slam.rviz` — fixed frame `map`, shows `/map`, `/scan`, robot model
- `maps/` — where saved maps go

## Prerequisites

```bash
sudo apt update
sudo apt install ros-lyrical-slam-toolbox ros-lyrical-nav2-map-server
```

`nav2_map_server` is only needed for saving the map to `.pgm` + `.yaml`.

## Run

```bash
# from the workspace root
make build PKGS="my_slam_pkg"
make slam
```

or explicitly:

```bash
ros2 launch my_slam_pkg slam.launch.py
```

Options:

```bash
make slam ARGS="rviz:=false"              # no RViz
ros2 launch my_slam_pkg slam.launch.py slam_params_file:=/path/to/params.yaml
```

## Drive around and watch the map grow

The Gazebo **Teleop** GUI plugin is already configured, so:

1. Click the Gazebo 3D view.
2. Drive with the arrow keys / on-screen pad (or use `make teleop` in another terminal).
3. Watch RViz: grey/black cells (`/map`) grow around the red scan points.
4. Robot stuck? Press **`r`** in the Gazebo window (respawn, map is kept).

The map only updates while the robot moves (scan matching), which is normal.

## Save the map

With the SLAM launch still running:

```bash
make save-map                 # -> src/my_slam_pkg/maps/playground.pgm + .yaml
make save-map MAP=lab_room    # custom name
```

Result (`map.yaml`) can be loaded later by Nav2 or `map_server`:

```bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=maps/playground.yaml
```

## Localization only (reuse a saved map)

Edit `config/mapper_params_online_async.yaml`:

```yaml
mode: localization
map_file_name: /absolute/path/to/maps/playground
map_start_pose: [0.0, 0.0, 0.0]
```

Then restart `make slam`. Use this when you already have a map and only need
the robot's pose in it.

## How it works (short version)

1. `/scan` (10 Hz LiDAR, ~6 Hz with software rendering) arrives in `lidar_link`.
2. slam_toolbox transforms it into `base_footprint` using TF.
3. **Scan matching** against recent scans estimates how far the robot moved; this
   corrects the wheel odometry drift.
4. Matched scans are rasterized into an occupancy grid at `resolution: 0.05` m.
5. When the robot revisits a place, **loop closure** redistributes the error, so
   the walls line up again.
6. `map -> odom` is published continuously; `odom -> base_footprint` still comes
   from the Gazebo diff-drive plugin.

## Tuning notes

| Parameter | Why this value |
|---|---|
| `minimum_travel_distance: 0.2` | playground is small, update more often than the 0.5 default |
| `minimum_travel_heading: 0.2` | same, for rotations |
| `map_update_interval: 1.0` | map appears in RViz faster |
| `max_laser_range: 10.0` | matches the simulated LiDAR range |
| `min_laser_range: 0.12` | matches the simulated LiDAR minimum |
| `transform_publish_period: 0.02` | smooth `map -> odom` at ~50 Hz |

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Map stays empty | no `/scan`, or TF incomplete — check `ros2 topic hz /scan` and `ros2 run tf2_tools view_frames` |
| Robot jumps in RViz | `use_sim_time` mismatch — make sure RViz/slam_toolbox both use sim time (default here) |
| "Message Filter dropping message" | scan arrived without a matching TF at that timestamp; usually harmless, check `/clock` is running |
| Map looks doubled/blurred | drive slower, or lower `minimum_travel_distance` |
| Map shifts / robot pose jumps after a wall bump | wheel odometry slipped while the wheels spun against the wall. `my_gazebo_pkg` ships `cmd_vel_guard`, which stops forward motion ~0.45 m before an obstacle; drive via `/cmd_vel_raw` so it stays active |
| slam_toolbox not found | install it (see Prerequisites) |
| `active samplers with a different type...` in RViz | known cosmetic RViz/Mesa bug ([ros2/rviz#463](https://github.com/ros2/rviz/issues/463)) — the map still renders, safe to ignore |
