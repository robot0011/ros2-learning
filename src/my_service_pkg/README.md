# my_service_pkg

A ROS 2 **service server & client** example (C++) using the custom service
`my_interfaces/srv/AddTwoInts`.

## Contents

| Package | Contents |
| --- | --- |
| `my_interfaces` | Definition of the `srv/AddTwoInts.srv` service |
| `my_service_pkg` | C++ server & client nodes + launch file |

Service definition:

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

Terminal 2 — client (sends `a` and `b`):

```bash
ros2 run my_service_pkg add_two_ints_client 3 5
```

Or run both at once:

```bash
ros2 launch my_service_pkg server_client.launch.py a:=10 b:=20
```

Inspect the service from a terminal:

```bash
ros2 service list
ros2 service type /add_two_ints
ros2 interface show my_interfaces/srv/AddTwoInts
ros2 service call /add_two_ints my_interfaces/srv/AddTwoInts "{a: 4, b: 6}"
```
