# ROS 2 C++ Learning Workspace

Workspace belajar **ROS 2 dengan C++ (`rclcpp`)**: dari topic, service, action,
TF, sampai pipeline point cloud LIDAR. Tiap package fokus membuktikan satu
konsep, dan masing-masing punya README yang menjelaskan alasan di balik kodenya
(bukan cuma "cara pakai").

Dikembangkan dan diuji di **ROS 2 Lyrical**. Sebagian besar konsepnya sama untuk
Humble/Jazzy, kecuali perbedaan kecil pada API antar distro.

## Isi workspace

| Package | Fokus | Demo |
|---|---|---|
| [`my_cpp_pkg`](src/my_cpp_pkg) | publisher/subscriber minimal | `ros2 launch my_cpp_pkg chatter_launch.py` |
| [`my_interfaces`](src/my_interfaces) | custom msg / srv / action | dipakai package lain |
| [`my_topic_pkg`](src/my_topic_pkg) | custom message + QoS | `ros2 launch my_topic_pkg topic_demo.launch.py` |
| [`my_service_pkg`](src/my_service_pkg) | service custom | `ros2 launch my_service_pkg server_client.launch.py` |
| [`my_action_pkg`](src/my_action_pkg) | action custom (goal/feedback/result) | `ros2 launch my_action_pkg action_demo.launch.py` |
| [`my_dual_action_pkg`](src/my_dual_action_pkg) | dua action berjalan paralel | `ros2 launch my_dual_action_pkg dual_action_demo.launch.py` |
| [`my_timer_pkg`](src/my_timer_pkg) | timer, executor, callback group | `ros2 launch my_timer_pkg timer_demo.launch.py` |
| [`my_tf_pkg`](src/my_tf_pkg) | TF2 + URDF + RViz | `ros2 launch my_tf_pkg tf_demo.launch.py` |
| [`my_composition_pkg`](src/my_composition_pkg) | `rclcpp_components`, single vs multi-thread | `ros2 launch my_composition_pkg executor_demo.launch.py` |
| [`my_lifecycle_pkg`](src/my_lifecycle_pkg) | lifecycle node + transisi state | `ros2 launch my_lifecycle_pkg lifecycle_demo.launch.py` |
| [`my_lidar_pkg`](src/my_lidar_pkg) | raycast LIDAR + PCL + TF + tracking | `ros2 launch my_lidar_pkg lidar_demo.launch.py` |

## Highlight: `my_lidar_pkg`

LIDAR 3D sintetis (360 x 16 sinar, FOV vertikal -15°..+15°) yang **menembakkan
sinar ke scene solid di frame `world`**, lalu mempublish titik tumbukan di frame
sensor. Node filter kemudian:

1. transform cloud `laser_frame -> base_link` lewat TF,
2. `VoxelGrid` + `PassThrough z`,
3. buang lantai dengan RANSAC,
4. `EuclideanClusterExtraction`,
5. lacak obstacle antar frame (id stabil di frame `world`).

Topic yang dihasilkan (namespace `/robot1`):

```text
/robot1/points           sensor_msgs/PointCloud2   frame laser_frame
/robot1/points_filtered  sensor_msgs/PointCloud2   frame base_link
/robot1/obstacles        visualization_msgs/MarkerArray
/robot1/scene            visualization_msgs/MarkerArray  (benda solid, ground truth)
```

Variasi yang bisa dicoba:

```bash
# LIDAR 2D: satu bidang horizontal
ros2 launch my_lidar_pkg lidar_demo.launch.py v_samples:=1

# tabung ketiga mengorbit
ros2 launch my_lidar_pkg lidar_demo.launch.py moving_obstacle:=true

# robot diam di tempat
ros2 launch my_lidar_pkg lidar_demo.launch.py robot_angular_speed:=0.0
```

Detail konsep, bug nyata yang pernah muncul, dan hasil pengukurannya ada di
[`src/my_lidar_pkg/README.md`](src/my_lidar_pkg/README.md).

## Prasyarat

- Linux + ROS 2 (dikembangkan di **Lyrical**)
- `colcon`, `rosdep`, compiler C++17
- PCL (`libpcl-dev`) dan `pcl_conversions`
- RViz2 untuk demo visual

Di Ubuntu, dependency ROS bisa dipasang lewat rosdep:

```bash
sudo rosdep init   # sekali saja, kalau belum pernah
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## Build

```bash
git clone https://github.com/robot0011/ros2-learning.git
cd ros2-learning

source /opt/ros/lyrical/setup.bash
make build
source install/setup.bash
```

Makefile menyediakan:

| Target | Fungsi |
|---|---|
| `make build` | build semua package |
| `make build PKGS="my_lidar_pkg"` | build package tertentu |
| `make build BUILD_TYPE=Release` | build dengan optimasi |
| `make test` | jalankan test |
| `make list` | daftar package |
| `make clean` | hapus `build/`, `install/`, `log/` |

## Catatan

- `build/`, `install/`, dan `log/` **tidak** masuk repo (lihat `.gitignore`).
- Semua node C++ memakai `rclcpp`; tidak ada dependency ke workspace lain di
  luar repo ini.
- Di WSL, launch demo LIDAR sudah men-set `QT_QPA_PLATFORM=xcb` supaya RViz
  bisa tampil lewat WSLg.
- Ini workspace belajar, jadi nama package masih generik (`my_*`) dan API bisa
  berubah.

## Lisensi

[MIT](LICENSE)
