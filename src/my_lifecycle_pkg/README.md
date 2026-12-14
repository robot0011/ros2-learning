# my_lifecycle_pkg

Demo of a **lifecycle node** (`rclcpp_lifecycle`): the node does not come up
ready immediately; it has controlled states, and each transition has its own callback.

## Why lifecycle?

A regular node starts "working" as soon as it is launched. On a real robot that is risky:

```text
sensor not ready     →  node is already publishing garbage
calibration not done →  robot is already commanded to move
maintenance needed   →  must restart, other processes die too
```

Lifecycle splits this into clear states that can be controlled from the outside.

## State machine

```text
              configure                activate
unconfigured ──────────> inactive ─────────────> active
     ^                      ^   │                    │
     │      cleanup         │   └──── deactivate <───┘
     └──────────────────────┘
```

| State | Meaning |
|---|---|
| `unconfigured` | initial; no resources yet |
| `inactive` | resources ready, but not working yet |
| `active` | working (publishing/processing data) |
| `finalized` | shut down; cannot be activated again |

| Transition | Callback |
|---|---|
| configure | `on_configure` — open the device, set up the publisher |
| activate | `on_activate` — start working |
| deactivate | `on_deactivate` — stop working |
| cleanup | `on_cleanup` — release resources |
| shutdown | `on_shutdown` — shut down |

## Structure

```text
src/my_lifecycle_pkg/
├── src/
│   ├── lifecycle_counter.cpp   # lifecycle node + publisher /count
│   └── state_monitor.cpp       # regular node: monitors /count + transition_event
├── launch/
│   ├── lifecycle_demo.launch.py      # manual (via CLI)
│   └── lifecycle_autostart.launch.py # launch file that drives the state
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Key parts of the code

### 1. Deriving from `LifecycleNode`

```cpp
class LifecycleCounter : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LifecycleCounter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode("lifecycle_counter", options)
  {}
};
```

### 2. Transition callbacks

```cpp
using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
{
  publisher_ = create_publisher<std_msgs::msg::Int32>("count", 10);
  return CallbackReturn::SUCCESS;
}
```

The return value `SUCCESS` / `FAILURE` / `ERROR` determines whether the transition
succeeds.

### 3. Lifecycle publisher

`create_publisher` on a `LifecycleNode` automatically returns a
**`LifecyclePublisher`**. The difference from a regular publisher:

```text
state active   → publish is actually sent
state inactive → publish is CALLED but the message is dropped
```

**Important (Lyrical):** in this version the lifecycle publisher is **not
activated automatically**. If you forget, a warning appears:

```text
[LifecyclePublisher]: Trying to publish message on the topic '/count',
but the publisher is not activated
```

So activate/deactivate it manually in the callbacks:

```cpp
CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
{
  publisher_->on_activate();
  ...
}

CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
{
  publisher_->on_deactivate();
  ...
}
```

### 4. Execution

`LifecycleNode` is not an `rclcpp::Node`, so `rclcpp::spin(node)` does not work.
Use an executor with `get_node_base_interface()`:

```cpp
rclcpp::executors::SingleThreadedExecutor executor;
executor.add_node(node->get_node_base_interface());
executor.spin();
```

## Build & run

```bash
cd ~/ros2_ws
make build PKGS="my_lifecycle_pkg"
source install/setup.bash
```

### Manual demo

```bash
ros2 launch my_lifecycle_pkg lifecycle_demo.launch.py
```

The node is intentionally left **`unconfigured`**. From another terminal:

```bash
ros2 lifecycle get /lifecycle_counter        # unconfigured [1]
ros2 lifecycle set /lifecycle_counter configure
ros2 lifecycle set /lifecycle_counter activate
ros2 lifecycle set /lifecycle_counter deactivate
ros2 lifecycle set /lifecycle_counter cleanup
```

Watch `/count` in another terminal:

```bash
ros2 topic echo /count
```

### Auto-start demo

```bash
ros2 launch my_lifecycle_pkg lifecycle_autostart.launch.py
```

The launch file drives the state:

```text
process start → configure → inactive → activate → active
```

How:

```python
RegisterEventHandler(OnProcessStart(target_action=lc_node, on_start=[configure]))
RegisterEventHandler(OnStateTransition(
    target_lifecycle_node=lc_node,
    start_state='configuring', goal_state='inactive',
    entities=[activate]))
```

## Expected results

| Action | `ros2 lifecycle get` | `/count` |
|---|---|---|
| just started | `unconfigured` | none |
| configure | `inactive` | none |
| activate | `active` | flowing |
| deactivate | `inactive` | stopped |
| activate again | `active` | flowing again |
| deactivate → cleanup | `unconfigured` | none |
| shutdown | `finalized` | none |

## Observing transitions

Lifecycle nodes automatically publish the topic:

```text
/lifecycle_counter/transition_event
```

`state_monitor` subscribes to it and prints:

```text
TRANSISI: unconfigured -> inactive  (configure)
TRANSISI: inactive -> active        (activate)
```

Manually:

```bash
ros2 topic echo /lifecycle_counter/transition_event
```

## When to use lifecycle?

It is used directly in real ecosystems:

| System | Example |
|---|---|
| Nav2 | all navigation nodes are lifecycle nodes |
| ros2_control | lifecycle controllers |
| sensor drivers | configure → activate |
| robot management | safe start/stop without restart |

It is less suitable when the node is very simple and does not need to be started/stopped.

## Common errors

| Symptom | Cause |
|---|---|
| `ros2 lifecycle set ...` → error | invalid transition from the current state (e.g. `cleanup` while `active`) |
| warning `publisher is not activated` | forgot `publisher_->on_activate()` in `on_activate` |
| `/count` empty even though `active` | publisher has not been `on_activate()`d |
| `rclcpp::spin(node)` does not compile | `LifecycleNode` needs an executor + `get_node_base_interface()` |
| transition returns to the initial state | callback returned `FAILURE`/`ERROR` |
| `transition_event` missing | node not created yet / wrong name |

The valid sequence when you want `cleanup` from `active`:

```text
active --deactivate--> inactive --cleanup--> unconfigured
```

You cannot go directly `active --cleanup-->`. This is the state machine's rule.

## Next steps

- Combine **composition + lifecycle**: load the lifecycle node into a container.
- **rosbag2 + testing**.
- **Namespace & remapping**.
