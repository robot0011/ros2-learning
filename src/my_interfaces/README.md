# my_interfaces

A collection of **custom interfaces** (messages, services, actions) used by the
other packages in this workspace. This package has no nodes; it only contains
`.msg`, `.srv`, and `.action` definitions that `rosidl_generate_interfaces`
generates into C++ code.

## Contents

### `msg/RobotStatus.msg`

```text
string robot_name
uint32 sequence
float64 battery_percent
bool is_charging
int32 mode
float64[3] position
```

Used by [`my_topic_pkg`](../my_topic_pkg) for the custom message + QoS demo.

### `srv/AddTwoInts.srv`

```text
int64 a
int64 b
---
int64 sum
```

Used by [`my_service_pkg`](../my_service_pkg).

### `action/CountTo.action`

```text
int32 target      # goal
---
int32 total       # result
---
int32 current     # feedback
```

Used by [`my_action_pkg`](../my_action_pkg).

### `action/CountDown.action`

```text
int32 start
---
int32 total
---
int32 current
```

Used by [`my_dual_action_pkg`](../my_dual_action_pkg).

## Section order within each file

- `.msg`: fields only
- `.srv`: request, then `---`, then response
- `.action`: goal, `---`, result, `---`, feedback

## Build

This package must be built **before** the packages that use it:

```bash
make build PKGS="my_interfaces"
# or build everything at once
make build
```

Check the installed interfaces:

```bash
ros2 interface list | grep my_interfaces
ros2 interface show my_interfaces/msg/RobotStatus
ros2 interface show my_interfaces/srv/AddTwoInts
ros2 interface show my_interfaces/action/CountTo
```
