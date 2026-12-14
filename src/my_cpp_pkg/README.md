# my_cpp_pkg

The most basic ROS 2 **publisher & subscriber** example in C++ (`rclcpp`).
It serves as the starting point before moving on to custom messages, services,
and actions.

## Contents

| Source | Executable | Role |
|---|---|---|
| `src/minimal_publisher.cpp` | `talker` | publish `std_msgs/String` to `/chatter` at 1 Hz |
| `src/minimal_subscriber.cpp` | `listener` | subscribe to `/chatter` and print its contents |
| `launch/chatter_launch.py` | — | start talker + listener together |

The `src/` folder also contains `add_two_ints_*.cpp`, which are service
experiments using `example_interfaces/srv/AddTwoInts`. The version that is built
and used in this workspace lives in [`my_service_pkg`](../my_service_pkg).

## Running

Two terminals:

```bash
ros2 run my_cpp_pkg talker
ros2 run my_cpp_pkg listener
```

Or use a single launch file:

```bash
ros2 launch my_cpp_pkg chatter_launch.py
```

Inspect the topic:

```bash
ros2 topic list
ros2 topic echo /chatter
ros2 topic hz /chatter
```

## What this covers

- node structure: constructor, `create_publisher` / `create_subscription`
- callbacks and `rclcpp::spin`
- the difference between "one process, one node" and a launch file that runs
  several executables
