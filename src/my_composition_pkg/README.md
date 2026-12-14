# my_composition_pkg

Demo **composition (`rclcpp_components`)**: beberapa node hidup dalam **satu
proses**, lalu dibandingkan single-threaded vs multi-threaded container.

## Ide dasar

Biasanya satu node = satu executable:

```text
ros2 run my_topic_pkg status_publisher   → proses 1
ros2 run my_topic_pkg status_subscriber  → proses 2
```

Dengan composition, node dibuild sebagai **shared library (plugin)** dan
di-load ke dalam sebuah **container**:

```text
component_container (1 proses, 1 executor)
├── /talker      (library libtalker_component.so)
├── /listener    (library liblistener_component.so)
├── /blocker     (library libblocker_component.so)
└── /heartbeat   (library libheartbeat_component.so)
```

Node tetap terpisah secara logis (`ros2 node list` melihat 4 node), tapi
secara proses hanya ada satu executable.

## Struktur

```text
src/my_composition_pkg/
├── src/
│   ├── talker_component.cpp      # publisher /counter
│   ├── listener_component.cpp    # subscriber /counter
│   ├── blocker_component.cpp     # callback yang sleep 2.5 detik
│   └── heartbeat_component.cpp   # tick 2 Hz
├── launch/
│   ├── components_demo.launch.py # talker + listener
│   └── executor_demo.launch.py   # blocker + heartbeat
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Perbedaan node biasa vs component

| | Node executable | Node component |
|---|---|---|
| Bentuk build | executable | shared library |
| Constructor | bebas | **wajib** `NodeOptions` |
| Registrasi | tidak perlu | `RCLCPP_COMPONENTS_REGISTER_NODE` |
| Dijalankan oleh | dirinya sendiri | container |
| Bisa di-load saat runtime | tidak | ya (`ros2 component load`) |
| Berbagi proses | tidak | ya |

Constructor component:

```cpp
explicit Talker(const rclcpp::NodeOptions & options)
: Node("talker", options)
{
  ...
}
```

Registrasi di akhir file:

```cpp
RCLCPP_COMPONENTS_REGISTER_NODE(my_composition_pkg::Talker)
```

## Bagian penting di CMake

```cmake
add_library(talker_component SHARED src/talker_component.cpp)
target_link_libraries(talker_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${std_msgs_TARGETS}
)
rclcpp_components_register_nodes(talker_component "my_composition_pkg::Talker")

# Di Lyrical, register_nodes hanya mendaftarkan metadata plugin.
# Library tetap harus di-install manual:
install(TARGETS talker_component
  LIBRARY DESTINATION lib
)
```

Kalau lupa `install(TARGETS ...)`, build sukses tapi saat load muncul:

```text
Failed to load library: could not load library
dlopen error: .../lib/libtalker_component.so: cannot open shared object file
```

## Build dan run

```bash
cd ~/ros2_ws
make build PKGS="my_composition_pkg"
source install/setup.bash
```

### Demo 1: dua node dalam satu proses

```bash
ros2 launch my_composition_pkg components_demo.launch.py
```

Cek dari terminal lain:

```bash
ros2 node list
```

```text
/demo_container
/talker
/listener
```

```bash
ros2 component list
```

```text
/demo_container
  1  /talker
  2  /listener
```

Lihat prosesnya — hanya ada **satu** `component_container`:

```bash
ps -ef | grep component_container | grep -v grep
```

### Demo 2: single-threaded vs multi-threaded

Single-threaded (default):

```bash
ros2 launch my_composition_pkg executor_demo.launch.py
```

Multi-threaded:

```bash
ros2 launch my_composition_pkg executor_demo.launch.py \
  container_executable:=component_container_mt
```

Isi demo:

| Component | Perilaku |
|---|---|
| `blocker` | timer 2 detik, tapi callback-nya `sleep` 2.5 detik |
| `heartbeat` | log `tick` setiap 0.5 detik |

Blocker mensimulasikan pemrosesan berat (misalnya point cloud) yang
memblokir callback.

## Hasil tes (9 detik)

| Container | Heartbeat tick | Perilaku |
|---|---|---|
| `component_container` | **4** | tick berhenti total selama blocker tidur |
| `component_container_mt` | **16** | tick tetap 2 Hz, blocker jalan paralel |

Contoh single-threaded:

```text
[heartbeat] tick 1
[heartbeat] tick 2
[heartbeat] tick 3
[blocker]   proses berat MULAI (tidur 2500 ms)
            ... tidak ada tick selama ±5.5 detik ...
[blocker]   proses berat SELESAI
[heartbeat] tick 4
```

Contoh multi-threaded:

```text
[heartbeat] tick 4
[heartbeat] tick 5
[heartbeat] tick 6   ← tetap jalan
[blocker]   proses berat MULAI
[heartbeat] tick 7
[heartbeat] tick 8
[blocker]   proses berat SELESAI
```

Kesimpulan: **container multi-threaded menyediakan thread, tapi callback tetap
bisa saling memblokir kalau berada di callback group yang sama.** Di demo ini
tiap node punya callback group default sendiri, jadi bisa paralel.

## Load / unload saat runtime

Tanpa launch:

```bash
# terminal 1
ros2 run rclcpp_components component_container

# terminal 2
ros2 component types | grep my_composition_pkg
ros2 component load /ComponentManager my_composition_pkg my_composition_pkg::Talker
ros2 component load /ComponentManager my_composition_pkg my_composition_pkg::Listener
ros2 component list
ros2 node list
```

Hasil:

```text
Loaded component 1 into '/ComponentManager' container node as '/talker'
Loaded component 2 into '/ComponentManager' container node as '/listener'
```

Unload:

```bash
ros2 component unload /ComponentManager 1
ros2 component unload /ComponentManager 2
```

Ini kelebihan utama composition: node bisa **ditambah/dihapus tanpa restart**
proses.

## `use_intra_process_comms`

Di `components_demo.launch.py` kedua component memakai:

```python
extra_arguments=[{'use_intra_process_comms': True}]
```

Artinya: karena publisher dan subscriber ada di **proses yang sama**, pesan bisa
dikirim lewat pointer (tanpa serialisasi DDS). Ini yang disebut **zero-copy /
intra-process communication**.

Syaratnya:

- publisher dan subscriber harus di proses yang sama,
- keduanya mengaktifkan `use_intra_process_comms`,
- pesan dikirim dengan `std::unique_ptr` (bukan copy).

Kalau syarat tidak terpenuhi, ROS 2 otomatis kembali ke jalur DDS biasa.

## Kapan pakai composition?

Cocok kalau:

- banyak node kecil yang saling kirim data besar (kamera, point cloud),
- ingin mengurangi overhead proses & serialisasi,
- ingin deploy sebagai satu proses (robot embedded),
- ingin load/unload node saat runtime.

Kurang cocok kalau:

- butuh isolasi crash (satu node mati tidak boleh menjatuhkan yang lain),
- node punya dependency/versi library yang bentrok,
- sedang debugging dan butuh proses terpisah.

## Error umum

| Gejala | Penyebab |
|---|---|
| `dlopen error ... .so not found` | library belum di-`install(TARGETS ...)` |
| `Failed to load node ... type not found` | nama plugin salah / class tidak diregistrasi |
| `component list` kosong | container belum jalan / namespace salah |
| Node tidak muncul | `RCLCPP_COMPONENTS_REGISTER_NODE` lupa ditulis |
| Compile error `NodeOptions` | constructor tidak menerima `const rclcpp::NodeOptions &` |

Cek plugin yang terdaftar:

```bash
ros2 component types | grep my_composition_pkg
```

## Selanjutnya

- **Lifecycle node**: `configure → activate → deactivate → cleanup`.
- Gabungkan composition + lifecycle: container berisi lifecycle node yang
  diaktifkan lewat launch.
- Setelah itu: `rosbag2` + testing.
