# my_tf_pkg

Demo **TF2 + URDF + RViz** versi 2D (C++).

Tujuan package ini: memahami bagaimana ROS 2 menyimpan hubungan antar frame
koordinat, lalu memvisualisasikannya sebagai robot di RViz.

## Pohon frame

```text
world
└── odom                    (static TF)
    └── base_link           (dynamic TF, robot bergerak)
        ├── laser_frame     (fixed joint dari URDF)
        └── camera_frame    (fixed joint dari URDF)
```

Siapa yang mempublish apa:

| Transform | Sumber | Jenis |
|---|---|---|
| `world -> odom` | `static_transform_publisher` | statis, topic `/tf_static` |
| `odom -> base_link` | node `odom_broadcaster` (C++) | dinamis, topic `/tf` |
| `base_link -> laser_frame` | `robot_state_publisher` dari URDF | fixed joint |
| `base_link -> camera_frame` | `robot_state_publisher` dari URDF | fixed joint |

Kenapa `world -> odom` dipisah dari `odom -> base_link`?

- `odom` adalah frame **kontinu tapi bisa drift** (odometri),
- `world`/`map` adalah frame **global yang tidak drift**,
- di Nav2 nanti ada `map -> odom -> base_link`. Memisahkan `odom` sejak awal
  membuat struktur ini terasa natural.

## Struktur

```text
src/my_tf_pkg/
├── src/
│   ├── odom_broadcaster.cpp   # publish TF dinamis odom -> base_link
│   └── tf_listener.cpp        # baca TF world -> laser_frame
├── urdf/
│   └── simple_robot.urdf      # badan, laser, kamera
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

Yang dijalankan launch:

1. `static_transform_publisher` untuk `world -> odom`,
2. `robot_state_publisher` yang membaca URDF dan mempublish `/robot_description`
   + TF joint fixed,
3. `odom_broadcaster` (robot bergerak melingkar),
4. `tf_listener` (membaca TF dan log posisi),
5. `rviz2` dengan config `tf_demo.rviz`.

Parameter launch:

| Argumen | Default | Arti |
|---|---|---|
| `use_rviz` | `true` | buka RViz atau tidak |
| `radius` | `1.0` | radius lintasan melingkar (meter) |
| `angular_speed` | `0.5` | kecepatan sudut (rad/s) |
| `publish_rate` | `30.0` | frekuensi TF dinamis (Hz) |

Contoh tanpa RViz (untuk cek TF saja):

```bash
ros2 launch my_tf_pkg tf_demo.launch.py use_rviz:=false
```

Robot lebih cepat:

```bash
ros2 launch my_tf_pkg tf_demo.launch.py radius:=2.0 angular_speed:=1.0
```

## Yang terlihat di RViz

- **Grid** di bidang XY,
- **TF** menampilkan sumbu dan nama frame: `world`, `odom`, `base_link`,
  `laser_frame`, `camera_frame`,
- **RobotModel** menampilkan badan biru, laser merah, dan kamera hijau,
- robot bergerak melingkar; sumbu `base_link` ikut berputar mengikuti yaw.

Kalau RobotModel tidak muncul:

1. cek **Fixed Frame** di Global Options = `world`,
2. cek **Description Topic** = `/robot_description`,
3. cek `ros2 topic echo /robot_description --once` ada isinya,
4. cek `ros2 run tf2_tools view_frames` untuk melihat tree.

## Verifikasi dari CLI

### Lihat transform tertentu

```bash
ros2 run tf2_ros tf2_echo world laser_frame
```

Output berisi translation dan rotation, diperbarui terus.

```bash
ros2 run tf2_ros tf2_echo odom base_link
```

### Lihat seluruh tree

```bash
ros2 run tf2_tools view_frames
xdg-open frames_*.pdf
```

Atau langsung:

```bash
ros2 run tf2_tools view_frames --help
```

### Lihat isi topic TF

```bash
ros2 topic echo /tf --once
ros2 topic echo /tf_static --once
```

- `/tf` = transform dinamis, dikirim terus-menerus,
- `/tf_static` = transform statis, dikirim sekali dengan QoS
  `transient_local` sehingga subscriber baru tetap menerimanya.

### Cek frekuensi

```bash
ros2 topic hz /tf
```

Harusnya sekitar `publish_rate` (default 30 Hz).

## Konsep penting

### Frame dan transform

TF menjawab pertanyaan:

> “Posisi suatu titik/frame di frame lain itu di mana, dan menghadap ke mana?”

Transform punya:

- **translation** `(x, y, z)` dalam meter,
- **rotation** dalam quaternion `(x, y, z, w)`,
- **timestamp**,
- **frame_id** (parent) dan **child_frame_id** (child).

Arah bacanya: `parent -> child`.

```cpp
tf.header.frame_id = odom_frame_;   // parent
tf.child_frame_id = base_frame_;   // child
```

### Static vs dynamic

| | Static | Dynamic |
|---|---|---|
| Topic | `/tf_static` | `/tf` |
| Dikirim | sekali | terus-menerus |
| QoS | `transient_local` | `volatile` |
| Contoh | posisi sensor di badan robot | posisi robot terhadap odom |
| Tool | `static_transform_publisher` | `TransformBroadcaster` |

Static TF **tidak berarti tidak boleh berubah selamanya**, tapi umumnya dipakai
untuk hal yang memang tidak berubah (mounting sensor). Kalau sering berubah,
pakai dynamic TF.

### Quaternion dan yaw

Rotasi 2D cukup satu sudut: **yaw** (putar terhadap sumbu Z).

```cpp
tf2::Quaternion q;
q.setRPY(0.0, 0.0, yaw);  // roll, pitch, yaw dalam radian
```

TF menyimpan rotasi sebagai quaternion, bukan yaw. Untuk membaca balik:

```cpp
tf2::Quaternion q(r.x, r.y, r.z, r.w);
double roll, pitch, yaw;
tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
```

Kenapa quaternion? Karena tidak mengalami *gimbal lock* dan lebih stabil untuk
rotasi 3D.

### URDF

URDF mendeskripsikan robot sebagai:

```text
link  = bagian kaku (badan, sensor, roda)
joint = hubungan parent -> child + origin + axis
```

Jenis joint:

| Joint | Arti |
|---|---|
| `fixed` | tidak bergerak, transform langsung dipublish |
| `revolute` | berputar dengan batas |
| `continuous` | berputar tanpa batas (roda) |
| `prismatic` | bergeser linear |

Di demo ini semua joint `fixed`, jadi `robot_state_publisher` bisa langsung
mempublish TF tanpa perlu `/joint_states`.

Kalau nanti ada joint bergerak, tambahkan `joint_state_publisher` (atau
`joint_state_publisher_gui`) supaya sudut joint terisi.

### robot_state_publisher

Tugasnya:

1. membaca parameter `robot_description` (isi URDF),
2. mempublish `/robot_description` untuk RViz,
3. mengubah URDF + `/joint_states` menjadi TF.

Jadi URDF **bukan** pengganti TF. URDF mendeskripsikan robot; TF adalah hasil
hitungan posisi frame pada waktu tertentu.

## Percobaan

### 1. Ganti frame yang dibaca listener

Listener bisa diarahkan ke frame lain:

```bash
ros2 run my_tf_pkg tf_listener --ros-args \
  -p target_frame:=world -p source_frame:=camera_frame
```

Bandingkan hasilnya dengan `laser_frame`.

### 2. Robot lebih besar / cepat

```bash
ros2 launch my_tf_pkg tf_demo.launch.py \
  radius:=3.0 angular_speed:=1.5 publish_rate:=50.0
```

Perhatikan:

- lintasan makin besar,

- yaw berubah makin cepat,

- `ros2 topic hz /tf` makin tinggi.

### 3. Hapus static TF `world -> odom`

Jalankan manual tanpa launch:

```bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id world --child-frame-id odom
```

Kalau `world -> odom` tidak ada, maka `world -> base_link` juga tidak bisa
dihitung. TF butuh **rantai frame yang utuh** dari parent ke child. Ini penyebab
paling umum error:

```text
Lookup would require extrapolation into the past
```

atau

```text
"world" passed to lookupTransform argument target_frame does not exist
```

### 4. Lihat waktu transform

```bash
ros2 run tf2_ros tf2_echo world base_link
```

`tf2_echo` menampilkan transform terbaru. Kalau ada frame yang belum pernah
dipublish, tool akan menunggu dan memberi peringatan.

## Error umum

| Gejala | Penyebab |
|---|---|
| RViz “No transform from [base_link] to [world]” | `world -> odom -> base_link` belum lengkap |
| RobotModel kosong | `/robot_description` tidak ada / topic salah |
| TF terlihat tapi tidak bergerak | `odom_broadcaster` tidak jalan |
| `tf2_echo` menunggu terus | parent/child salah, atau belum ada publisher |
| Transform “extrapolation into the future” | timestamp tidak sinkron |

## Catatan WSL2 / WSLg

Kalau RViz **muncul sebentar lalu mati** dengan log seperti ini:

```text
RenderingAPIException: Invalid parentWindowHandle (wrong server or screen)
in GLXWindow::create
...
Unable to create the rendering window after 100 tries
```

penyebabnya bukan TF/URDF, tapi Qt memilih backend **Wayland** sementara
OGRE/RViz butuh **X11 (GLX)**. Launch file ini sudah memaksa node RViz memakai
`QT_QPA_PLATFORM=xcb`, jadi seharusnya langsung aman.

Untuk tool Qt lain (misalnya `rqt`), set permanen di shell:

```bash
echo 'export QT_QPA_PLATFORM=xcb' >> ~/.bashrc
source ~/.bashrc
```

Alternatif saat menjalankan manual:

```bash
QT_QPA_PLATFORM=xcb ros2 launch my_tf_pkg tf_demo.launch.py
```

Cek backend yang dipakai Qt:

```bash
echo "$XDG_SESSION_TYPE / $WAYLAND_DISPLAY / $DISPLAY"
```

## Bagian penting di kode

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

`tf2::TimePointZero` artinya “ambil transform terbaru yang tersedia”.

## Selanjutnya

1. **3D + quaternion**: tambahkan roll/pitch, kamera miring.
2. **Joint bergerak**: `continuous` wheel + `joint_state_publisher`.
3. **Odometry**: publish `nav_msgs/Odometry` dari node yang sama.
4. **`map -> odom -> base_link`**: struktur TF yang dipakai Nav2.
5. **Robot asli**: ganti URDF dengan model dari CAD / `xacro`.
