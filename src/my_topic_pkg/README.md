# my_topic_pkg

Demo **custom message + topic + QoS** di ROS 2 (C++).

Package ini melengkapi `my_service_pkg` dan `my_action_pkg`: kalau service dan
action sudah pakai interface custom, sekarang topic juga.

## Interface

`my_interfaces/msg/RobotStatus.msg`:

```text
string robot_name
uint32 sequence
float64 battery_percent
bool is_charging
int32 mode
float64[3] position
```

Yang dipelajari dari message ini:

- tipe dasar: `string`, `uint32`, `float64`, `bool`, `int32`,
- **array fixed-size**: `float64[3] position`,
- field bernama, bukan sekadar `std_msgs/String`.

## Struktur

```text
src/my_interfaces/msg/RobotStatus.msg
src/my_interfaces/CMakeLists.txt

src/my_topic_pkg/
├── src/
│   ├── status_publisher.cpp
│   ├── status_subscriber.cpp
│   └── qos_utils.hpp
├── launch/
│   └── topic_demo.launch.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Konsep QoS

QoS = aturan kualitas pengiriman topic. Tiga yang dipakai di demo ini:

| Policy | Nilai | Arti |
|---|---|---|
| Reliability | `reliable` | pesan dijamin sampai (retry) |
| | `best_effort` | tidak retry, bisa hilang |
| Durability | `volatile` | hanya pesan baru |
| | `transient_local` | simpan pesan terakhir untuk subscriber baru |
| History | `keep_last(n)` | simpan n pesan terakhir |
| | `keep_all` | simpan semua (hati-hati memory) |
| Depth | angka | panjang queue untuk `keep_last` |

### Kompatibilitas

Publisher dan subscriber harus kompatibel:

| Publisher | Subscriber | Hasil |
|---|---|---|
| `reliable` | `reliable` | ✅ |
| `reliable` | `best_effort` | ✅ (publisher lebih kuat) |
| `best_effort` | `reliable` | ❌ tidak nyambung |
| `transient_local` | `transient_local` | ✅ + dapat history |
| `transient_local` | `volatile` | ✅ tapi tanpa history |
| `volatile` | `transient_local` | ❌ tidak nyambung |

Kalau tidak kompatibel, subscription tetap dibuat, tapi **tidak ada pesan**
yang mengalir. Cek dengan:

```bash
ros2 topic info /robot_status -v
```

## Parameter publisher

| Parameter | Default | Arti |
|---|---|---|
| `robot_name` | `robot_1` | nama robot di message |
| `rate_hz` | `1.0` | frekuensi publish |
| `reliability` | `reliable` | `reliable` / `best_effort` |
| `durability` | `volatile` | `volatile` / `transient_local` |
| `history` | `keep_last` | `keep_last` / `keep_all` |
| `depth` | `10` | queue depth untuk `keep_last` |

## Parameter subscriber

| Parameter | Default |
|---|---|
| `reliability` | `reliable` |
| `durability` | `volatile` |
| `history` | `keep_last` |
| `depth` | `10` |

## Build

```bash
cd ~/ros2_ws
make build PKGS="my_interfaces my_topic_pkg"
source install/setup.bash
```

## Run

Terminal 1:

```bash
ros2 run my_topic_pkg status_publisher
```

Terminal 2:

```bash
ros2 run my_topic_pkg status_subscriber
```

Atau lewat launch:

```bash
ros2 launch my_topic_pkg topic_demo.launch.py
```

Launch menjalankan publisher dulu, lalu subscriber setelah
`subscriber_delay_s` (default 2 detik).

## Skenario percobaan

### 1. Reliable + volatile (default)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py rate_hz:=2.0
```

Subscriber hanya menerima pesan **baru** setelah dia aktif. Pesan lama tidak
dikirim ulang.

### 2. Transient local + late joiner

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  rate_hz:=2.0 \
  publisher_durability:=transient_local \
  subscriber_durability:=transient_local \
  subscriber_delay_s:=2.0
```

Subscriber baru langsung menerima **history** yang disimpan publisher,
misalnya `seq=0, 1, 2, 3`, lalu lanjut pesan live.

Dengan `publisher_depth:=1`:

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  rate_hz:=2.0 \
  publisher_durability:=transient_local \
  subscriber_durability:=transient_local \
  publisher_depth:=1 subscriber_depth:=1 \
  subscriber_delay_s:=2.0
```

Subscriber hanya menerima **satu pesan terakhir** dari history, misalnya
`seq=3`, lalu live `seq=4, 5, ...`.

### 3. Best effort publisher + reliable subscriber (tidak kompatibel)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  publisher_reliability:=best_effort \
  subscriber_reliability:=reliable
```

Hasil: subscriber **tidak menerima pesan**. Cek QoS-nya:

```bash
ros2 topic info /robot_status -v
```

### 4. Reliable publisher + best effort subscriber (kompatibel)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  publisher_reliability:=reliable \
  subscriber_reliability:=best_effort
```

Hasil: pesan tetap masuk, karena publisher menawarkan jaminan lebih tinggi.

### 5. Volatile publisher + transient local subscriber (tidak kompatibel)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  publisher_durability:=volatile \
  subscriber_durability:=transient_local
```

Hasil: tidak ada pesan. Subscriber minta history, publisher tidak menyediakan.

### 6. Keep all

```bash
ros2 run my_topic_pkg status_publisher --ros-args \
  -p history:=keep_all -p rate_hz:=2.0
```

```bash
ros2 run my_topic_pkg status_subscriber --ros-args \
  -p history:=keep_all
```

`keep_all` menyimpan semua pesan di queue. Untuk data besar/cepat, ini bisa
makan memory. Biasanya `keep_last` lebih aman.

## Cek dari CLI

```bash
ros2 interface show my_interfaces/msg/RobotStatus
ros2 topic list
ros2 topic info /robot_status -v
ros2 topic echo /robot_status
ros2 topic hz /robot_status
```

`ros2 topic echo` dan `hz` memakai QoS default. Di Lyrical, `echo` memakai
profil `sensor_data` (umumnya `best_effort` + `volatile`). Kalau butuh QoS
tertentu, gunakan opsi `--qos-reliability` / `--qos-durability`, misalnya:

```bash
ros2 topic echo /robot_status --qos-durability transient_local
```

## Bagian penting di kode

QoS dibuat dari parameter:

```cpp
const auto qos = make_qos(reliability, durability, history, depth);
publisher_ = create_publisher<my_interfaces::msg::RobotStatus>(
  "robot_status", qos);
```

Subscriber:

```cpp
subscription_ = create_subscription<my_interfaces::msg::RobotStatus>(
  "robot_status", qos,
  [this](const my_interfaces::msg::RobotStatus & msg) {on_status(msg);});
```

QoS **ditentukan saat startup**. Kalau parameter diubah lewat
`ros2 param set`, publisher/subscriber perlu dibuat ulang supaya QoS baru
berlaku. Di demo ini QoS dibaca sekali di constructor.

## Kapan pakai QoS apa?

| Data | Saran |
|---|---|
| Sensor kamera/lidar (cepat, boleh hilang) | `best_effort`, `volatile`, depth kecil |
| Command penting | `reliable`, `volatile` |
| Peta / konfigurasi / status terakhir | `reliable`, `transient_local`, depth 1 |
| Data debug | `best_effort`, depth kecil |

Intinya:

```text
reliable        → jangan sampai hilang
best_effort     → utamakan throughput, boleh hilang
volatile        → hanya pesan baru
transient_local → subscriber baru dapat pesan terakhir
depth           → berapa banyak yang disimpan/di-queue
```
