# my_cpp_pkg

Contoh paling dasar **publisher & subscriber** ROS 2 dalam C++ (`rclcpp`).
Dipakai sebagai pijakan sebelum masuk ke custom message, service, dan action.

## Isi

| Source | Executable | Peran |
|---|---|---|
| `src/minimal_publisher.cpp` | `talker` | publish `std_msgs/String` ke `/chatter` 1 Hz |
| `src/minimal_subscriber.cpp` | `listener` | subscribe `/chatter` dan print isinya |
| `launch/chatter_launch.py` | — | jalankan talker + listener sekaligus |

Di folder `src/` juga ada `add_two_ints_*.cpp`, yaitu eksperimen service memakai
`example_interfaces/srv/AddTwoInts`. Versi yang dibangun dan dipakai di
workspace ini ada di [`my_service_pkg`](../my_service_pkg).

## Menjalankan

Dua terminal:

```bash
ros2 run my_cpp_pkg talker
ros2 run my_cpp_pkg listener
```

Atau satu launch file:

```bash
ros2 launch my_cpp_pkg chatter_launch.py
```

Cek topic-nya:

```bash
ros2 topic list
ros2 topic echo /chatter
ros2 topic hz /chatter
```

## Yang dipelajari

- struktur node: constructor, `create_publisher` / `create_subscription`
- callback dan `rclcpp::spin`
- perbedaan "satu proses satu node" vs launch file yang menjalankan beberapa
  executable
