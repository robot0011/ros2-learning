# my_composition_pkg

A demo of **composition (`rclcpp_components`)**: several nodes live inside a
**single process**, then a single-threaded container is compared against a
multi-threaded one.

## Basic idea

Normally one node = one executable:

```text
ros2 run my_topic_pkg status_publisher   → process 1
ros2 run my_topic_pkg status_subscriber  → process 2
```

With composition, nodes are built as **shared libraries (plugins)** and loaded
into a **container**:

```text
component_container (1 process, 1 executor)
├── /talker      (library libtalker_component.so)
├── /listener    (library liblistener_component.so)
├── /blocker     (library libblocker_component.so)
└── /heartbeat   (library libheartbeat_component.so)
```

The nodes stay logically separate (`ros2 node list` shows 4 nodes), but at the
process level there is only one executable.

## Structure

```text
src/my_composition_pkg/
├── src/
│   ├── talker_component.cpp      # publisher /counter
│   ├── listener_component.cpp    # subscriber /counter
│   ├── blocker_component.cpp     # callback that sleeps for 2.5 seconds
│   └── heartbeat_component.cpp   # 2 Hz tick
├── launch/
│   ├── components_demo.launch.py # talker + listener
│   └── executor_demo.launch.py   # blocker + heartbeat
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Regular node vs component

| | Node executable | Node component |
|---|---|---|
| Build artifact | executable | shared library |
| Constructor | anything | **must** take `NodeOptions` |
| Registration | not needed | `RCLCPP_COMPONENTS_REGISTER_NODE` |
| Run by | itself | container |
| Loadable at runtime | no | yes (`ros2 component load`) |
| Shares a process | no | yes |

Component constructor:

```cpp
explicit Talker(const rclcpp::NodeOptions & options)
: Node("talker", options)
{
  ...
}
```

Registration at the end of the file:

```cpp
RCLCPP_COMPONENTS_REGISTER_NODE(my_composition_pkg::Talker)
```

## Key parts of the CMake

```cmake
add_library(talker_component SHARED src/talker_component.cpp)
target_link_libraries(talker_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${std_msgs_TARGETS}
)
rclcpp_components_register_nodes(talker_component "my_composition_pkg::Talker")

# In Lyrical, register_nodes only registers the plugin metadata.
# The library still has to be installed manually:
install(TARGETS talker_component
  LIBRARY DESTINATION lib
)
```

If you forget `install(TARGETS ...)`, the build succeeds but loading fails with:

```text
Failed to load library: could not load library
dlopen error: .../lib/libtalker_component.so: cannot open shared object file
```

## Build and run

```bash
cd ~/ros2_ws
make build PKGS="my_composition_pkg"
source install/setup.bash
```

### Demo 1: two nodes in one process

```bash
ros2 launch my_composition_pkg components_demo.launch.py
```

Check from another terminal:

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

Look at the process — there is only **one** `component_container`:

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

What the demo contains:

| Component | Behavior |
|---|---|
| `blocker` | 2-second timer, but its callback `sleep`s for 2.5 seconds |
| `heartbeat` | logs `tick` every 0.5 seconds |

The blocker simulates heavy processing (such as a point cloud) that blocks the
callback.

## Test results (9 seconds)

| Container | Heartbeat ticks | Behavior |
|---|---|---|
| `component_container` | **4** | ticks stop completely while the blocker is sleeping |
| `component_container_mt` | **16** | ticks keep running at 2 Hz, the blocker runs in parallel |

Single-threaded example:

```text
[heartbeat] tick 1
[heartbeat] tick 2
[heartbeat] tick 3
[blocker]   proses berat MULAI (tidur 2500 ms)
            ... tidak ada tick selama ±5.5 detik ...
[blocker]   proses berat SELESAI
[heartbeat] tick 4
```

Multi-threaded example:

```text
[heartbeat] tick 4
[heartbeat] tick 5
[heartbeat] tick 6   ← tetap jalan
[blocker]   proses berat MULAI
[heartbeat] tick 7
[heartbeat] tick 8
[blocker]   proses berat SELESAI
```

Conclusion: **a multi-threaded container provides threads, but callbacks can
still block each other if they are in the same callback group.** In this demo
each node has its own default callback group, so they can run in parallel.

## Loading / unloading at runtime

Without a launch file:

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

Result:

```text
Loaded component 1 into '/ComponentManager' container node as '/talker'
Loaded component 2 into '/ComponentManager' container node as '/listener'
```

Unload:

```bash
ros2 component unload /ComponentManager 1
ros2 component unload /ComponentManager 2
```

This is the main advantage of composition: nodes can be **added or removed
without restarting** the process.

## `use_intra_process_comms`

In `components_demo.launch.py` both components use:

```python
extra_arguments=[{'use_intra_process_comms': True}]
```

This means: because the publisher and subscriber are in the **same process**,
messages can be delivered by pointer (no DDS serialization). This is what is
called **zero-copy / intra-process communication**.

The requirements are:

- the publisher and subscriber must be in the same process,
- both must enable `use_intra_process_comms`,
- messages must be sent as `std::unique_ptr` (not a copy).

If the requirements are not met, ROS 2 automatically falls back to the regular
DDS path.

## When to use composition

Good fit when:

- many small nodes exchange large data (camera, point cloud),
- you want to reduce process and serialization overhead,
- you want to deploy as a single process (embedded robot),
- you want to load/unload nodes at runtime.

Poor fit when:

- you need crash isolation (one node dying must not take down the others),
- the nodes have conflicting library dependencies or versions,
- you are debugging and need separate processes.

## Common errors

| Symptom | Cause |
|---|---|
| `dlopen error ... .so not found` | the library is not covered by `install(TARGETS ...)` |
| `Failed to load node ... type not found` | wrong plugin name / class not registered |
| `component list` is empty | container is not running / wrong namespace |
| Node does not show up | `RCLCPP_COMPONENTS_REGISTER_NODE` was forgotten |
| Compile error on `NodeOptions` | constructor does not take `const rclcpp::NodeOptions &` |

Check the registered plugins:

```bash
ros2 component types | grep my_composition_pkg
```

## Next steps

- **Lifecycle nodes**: `configure → activate → deactivate → cleanup`.
- Combine composition + lifecycle: a container holding lifecycle nodes that are
  activated from the launch file.
- After that: `rosbag2` + testing.
