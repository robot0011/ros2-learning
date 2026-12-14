# my_timer_pkg

Demo **timer + executor + callback group** di ROS 2 (C++).

Tujuannya: membuktikan kapan callback boleh jalan **paralel** dan kapan harus
**saling menunggu**.

## Konsep singkat

| Istilah | Arti |
| --- | --- |
| **Timer** | Penjadwal callback periodik (`create_wall_timer`) |
| **Executor** | Mesin yang menjalankan callback. Default: single-threaded |
| **MultiThreadedExecutor** | Executor dengan beberapa thread |
| **Callback group** | Aturan callback mana yang boleh jalan bersamaan |
| **MutuallyExclusive** | Callback dalam group yang sama tidak boleh tumpang tindih |
| **Reentrant** | Callback dalam group yang sama boleh jalan bersamaan |

Node ini punya 2 timer:

- `fast` → tiap 500 ms
- `slow` → tiap 1000 ms

Masing-masing callback "kerja" selama `busy_ms` (default 700 ms). Karena 700 ms
lebih lama dari periode `fast` (500 ms), akan kelihatan apakah timer saling
menunggu atau tidak.

## Parameter

| Parameter | Default | Arti |
| --- | --- | --- |
| `fast_period_ms` | `500` | periode timer fast |
| `slow_period_ms` | `1000` | periode timer slow |
| `busy_ms` | `700` | lama callback "bekerja" |
| `separate_groups` | `true` | `true` = group terpisah, `false` = group sama |

Parameter dibaca **setiap callback**, jadi `busy_ms` bisa diubah saat node
jalan:

```bash
ros2 param set /timer_demo busy_ms 100
```

## Build

```bash
cd ~/ros2_ws
make build PKGS=my_timer_pkg
source install/setup.bash
```

## Run

Group **terpisah** (boleh paralel):

```bash
ros2 run my_timer_pkg timer_demo
```

Group **sama** (callback saling menunggu):

```bash
ros2 run my_timer_pkg timer_demo --ros-args -p separate_groups:=false
```

Lewat launch:

```bash
ros2 launch my_timer_pkg timer_demo.launch.py separate_groups:=false busy_ms:=400
```

## Hasil yang terlihat

### Group sama → tidak pernah tumpang tindih

```text
[fast] START  (thread ...)
[fast] SELESAI (thread ...)
[slow] START  (thread ...)
[slow] SELESAI (thread ...)
[fast] START  ...
```

`slow` **menunggu** `fast` selesai, walaupun executor punya banyak thread.
Akibatnya timer melar/drift: callback tidak jalan tepat waktu.

### Group terpisah → boleh tumpang tindih

```text
[fast] START  (thread A)
[slow] START  (thread B)     <-- mulai saat fast masih bekerja
[fast] SELESAI (thread A)
[slow] SELESAI (thread B)
```

Dua callback berjalan di **thread berbeda** pada saat yang sama.

## Kenapa bisa begitu?

`SingleThreadedExecutor` cuma punya 1 thread → semua callback antre, terlepas
dari callback group.

`MultiThreadedExecutor` punya banyak thread, tapi **callback group** yang
menentukan boleh-tidaknya tumpang tindih:

- `MutuallyExclusive` + group sama → dilindungi, tidak boleh reentrant
- `MutuallyExclusive` + group berbeda → boleh paralel
- `Reentrant` → boleh paralel walau group sama

Jadi parallelism butuh **dua syarat**:

1. executor punya lebih dari satu thread,
2. callback-nya tidak dilindungi group yang sama.

## Hubungan dengan action server

Di `my_action_pkg`, `execute()` dijalankan lewat `std::thread` manual karena
contoh itu memakai `rclcpp::spin()` biasa (single-threaded).

Pola ROS-native-nya:

- pakai `MultiThreadedExecutor`,
- taruh callback action di callback group yang sesuai,
- atau pakai `Reentrant` bila memang ingin callback bisa bersamaan.

Tanpa itu, callback yang lama akan menahan callback lain — persis seperti
mode "group sama" di demo ini.
