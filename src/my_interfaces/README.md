# my_interfaces

Kumpulan **interface custom** (message, service, action) yang dipakai package
lain di workspace ini. Package ini tidak punya node; isinya hanya definisi
`.msg`, `.srv`, dan `.action` yang di-generate menjadi kode C++ oleh
`rosidl_generate_interfaces`.

## Isi

### `msg/RobotStatus.msg`

```text
string robot_name
uint32 sequence
float64 battery_percent
bool is_charging
int32 mode
float64[3] position
```

Dipakai oleh [`my_topic_pkg`](../my_topic_pkg) untuk demo custom message + QoS.

### `srv/AddTwoInts.srv`

```text
int64 a
int64 b
---
int64 sum
```

Dipakai oleh [`my_service_pkg`](../my_service_pkg).

### `action/CountTo.action`

```text
int32 target      # goal
---
int32 total       # result
---
int32 current     # feedback
```

Dipakai oleh [`my_action_pkg`](../my_action_pkg).

### `action/CountDown.action`

```text
int32 start
---
int32 total
---
int32 current
```

Dipakai oleh [`my_dual_action_pkg`](../my_dual_action_pkg).

## Urutan bagian file

- `.msg`: hanya field
- `.srv`: request, lalu `---`, lalu response
- `.action`: goal, `---`, result, `---`, feedback

## Build

Package ini harus di-build **sebelum** package yang memakainya:

```bash
make build PKGS="my_interfaces"
# atau langsung semuanya
make build
```

Cek interface yang sudah terpasang:

```bash
ros2 interface list | grep my_interfaces
ros2 interface show my_interfaces/msg/RobotStatus
ros2 interface show my_interfaces/srv/AddTwoInts
ros2 interface show my_interfaces/action/CountTo
```
