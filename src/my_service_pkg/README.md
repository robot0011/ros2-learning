# my_service_pkg

Contoh **service server & client** ROS 2 (C++) dengan service custom
`my_interfaces/srv/AddTwoInts`.

## Isi

| Package | Isi |
| --- | --- |
| `my_interfaces` | Definisi service `srv/AddTwoInts.srv` |
| `my_service_pkg` | Node server & client C++ + launch file |

Definisi service:

```
int64 a
int64 b
---
int64 sum
```

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select my_interfaces my_service_pkg
source install/setup.bash
```

## Run

Terminal 1 — server:

```bash
ros2 run my_service_pkg add_two_ints_server
```

Terminal 2 — client (kirim `a` dan `b`):

```bash
ros2 run my_service_pkg add_two_ints_client 3 5
```

Atau jalankan keduanya sekaligus:

```bash
ros2 launch my_service_pkg server_client.launch.py a:=10 b:=20
```

Cek service dari terminal:

```bash
ros2 service list
ros2 service type /add_two_ints
ros2 interface show my_interfaces/srv/AddTwoInts
ros2 service call /add_two_ints my_interfaces/srv/AddTwoInts "{a: 4, b: 6}"
```
