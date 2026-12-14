# my_topic_pkg

Demo of **custom messages + topics + QoS** in ROS 2 (C++).

This package completes `my_service_pkg` and `my_action_pkg`: the service and
action packages already use custom interfaces, and now the topic package does
too.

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

What this message demonstrates:

- primitive types: `string`, `uint32`, `float64`, `bool`, `int32`,
- **fixed-size array**: `float64[3] position`,
- named fields instead of a plain `std_msgs/String`.

## Structure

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

## QoS concepts

QoS = the delivery-quality policy for a topic. This demo uses three of them:

| Policy | Value | Meaning |
|---|---|---|
| Reliability | `reliable` | messages are guaranteed to arrive (retry) |
| | `best_effort` | no retry, messages may be dropped |
| Durability | `volatile` | new messages only |
| | `transient_local` | keeps the last message for new subscribers |
| History | `keep_last(n)` | keeps the last n messages |
| | `keep_all` | keeps all messages (watch your memory) |
| Depth | number | queue length for `keep_last` |

### Compatibility

Publisher and subscriber QoS must be compatible:

| Publisher | Subscriber | Result |
|---|---|---|
| `reliable` | `reliable` | ✅ |
| `reliable` | `best_effort` | ✅ (publisher offers more) |
| `best_effort` | `reliable` | ❌ no connection |
| `transient_local` | `transient_local` | ✅ + receives history |
| `transient_local` | `volatile` | ✅ but no history |
| `volatile` | `transient_local` | ❌ no connection |

When QoS is incompatible, the subscription is still created, but **no
messages** flow. Check it with:

```bash
ros2 topic info /robot_status -v
```

## Publisher parameters

| Parameter | Default | Meaning |
|---|---|---|
| `robot_name` | `robot_1` | robot name in the message |
| `rate_hz` | `1.0` | publish rate |
| `reliability` | `reliable` | `reliable` / `best_effort` |
| `durability` | `volatile` | `volatile` / `transient_local` |
| `history` | `keep_last` | `keep_last` / `keep_all` |
| `depth` | `10` | queue depth for `keep_last` |

## Subscriber parameters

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

Or via launch:

```bash
ros2 launch my_topic_pkg topic_demo.launch.py
```

The launch file starts the publisher first, then the subscriber after
`subscriber_delay_s` (default 2 seconds).

## Experiment scenarios

### 1. Reliable + volatile (default)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py rate_hz:=2.0
```

The subscriber only receives messages published **after** it becomes active.
Older messages are not resent.

### 2. Transient local + late joiner

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  rate_hz:=2.0 \
  publisher_durability:=transient_local \
  subscriber_durability:=transient_local \
  subscriber_delay_s:=2.0
```

The new subscriber immediately receives the **history** stored by the
publisher, for example `seq=0, 1, 2, 3`, and then continues with live messages.

With `publisher_depth:=1`:

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  rate_hz:=2.0 \
  publisher_durability:=transient_local \
  subscriber_durability:=transient_local \
  publisher_depth:=1 subscriber_depth:=1 \
  subscriber_delay_s:=2.0
```

The subscriber receives only the **last single message** from history, for
example `seq=3`, then live messages `seq=4, 5, ...`.

### 3. Best effort publisher + reliable subscriber (incompatible)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  publisher_reliability:=best_effort \
  subscriber_reliability:=reliable
```

Result: the subscriber **receives no messages**. Check the QoS:

```bash
ros2 topic info /robot_status -v
```

### 4. Reliable publisher + best effort subscriber (compatible)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  publisher_reliability:=reliable \
  subscriber_reliability:=best_effort
```

Result: messages still arrive, because the publisher offers a stronger
guarantee.

### 5. Volatile publisher + transient local subscriber (incompatible)

```bash
ros2 launch my_topic_pkg topic_demo.launch.py \
  publisher_durability:=volatile \
  subscriber_durability:=transient_local
```

Result: no messages. The subscriber asks for history, and the publisher does
not provide any.

### 6. Keep all

```bash
ros2 run my_topic_pkg status_publisher --ros-args \
  -p history:=keep_all -p rate_hz:=2.0
```

```bash
ros2 run my_topic_pkg status_subscriber --ros-args \
  -p history:=keep_all
```

`keep_all` keeps every message in the queue. For large or fast data, this can
consume memory. `keep_last` is usually the safer choice.

## Inspect from the CLI

```bash
ros2 interface show my_interfaces/msg/RobotStatus
ros2 topic list
ros2 topic info /robot_status -v
ros2 topic echo /robot_status
ros2 topic hz /robot_status
```

`ros2 topic echo` and `hz` use the default QoS. In Lyrical, `echo` uses the
`sensor_data` profile (generally `best_effort` + `volatile`). If you need a
specific QoS, use the `--qos-reliability` / `--qos-durability` options, for
example:

```bash
ros2 topic echo /robot_status --qos-durability transient_local
```

## Key parts of the code

QoS is built from parameters:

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

QoS is **fixed at startup**. If you change a parameter with `ros2 param set`,
the publisher/subscriber must be recreated for the new QoS to take effect. In
this demo, QoS is read once in the constructor.

## When to use which QoS

| Data | Recommendation |
|---|---|
| Camera/lidar sensor data (fast, drops acceptable) | `best_effort`, `volatile`, small depth |
| Critical commands | `reliable`, `volatile` |
| Maps / configuration / latest status | `reliable`, `transient_local`, depth 1 |
| Debug data | `best_effort`, small depth |

In short:

```text
reliable        → never lose a message
best_effort     → prioritize throughput, drops acceptable
volatile        → new messages only
transient_local → new subscribers get the last message
depth           → how many messages are stored/queued
```
