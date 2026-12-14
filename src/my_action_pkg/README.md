# my_action_pkg

Example of a ROS 2 **action server & client** (C++) using the custom action
`my_interfaces/action/CountTo`.

## Action definition

The sections in a `.action` file are ordered **goal → result → feedback**:

```
int32 target      # goal    : count from 1 up to target
---
int32 total       # result  : total count that was reached
---
int32 current     # feedback: number currently being processed
```

Unlike a service, an action can:

- send **feedback** repeatedly while the task runs,
- be **canceled** midway,
- produce a **result** at the end.

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select my_interfaces my_action_pkg
source install/setup.bash
```

## Run

Terminal 1 — server:

```bash
ros2 run my_action_pkg count_server
```

Terminal 2 — client (count to 10, normal completion):

```bash
ros2 run my_action_pkg count_client 10
```

Client that cancels after the 4th feedback message:

```bash
ros2 run my_action_pkg count_client 10 4
```

Or via launch (parameters are read from `config/*.yaml`):

```bash
ros2 launch my_action_pkg action_demo.launch.py target:=10 cancel_after:=4
```

## Parameters

### Server (`count_server`)

| Parameter | Default | Meaning |
|---|---|---|
| `count_delay_ms` | `500` | delay per number (smaller is faster) |
| `startup_delay_ms` | `200` | delay before the first feedback |
| `max_target` | `100` | maximum accepted target; anything above is rejected |

Change at launch time:

```bash
ros2 run my_action_pkg count_server --ros-args \
  -p count_delay_ms:=200 -p max_target:=20
```

Change while the node is running:

```bash
ros2 param list /count_server
ros2 param get /count_server count_delay_ms
ros2 param set /count_server count_delay_ms 1000
ros2 param set /count_server max_target 5
```

Invalid values are rejected (via `add_on_set_parameters_callback`):

```bash
$ ros2 param set /count_server count_delay_ms -5
Setting parameter failed: count_delay_ms must be >= 0
```

### Client (`count_client`)

| Parameter | Default | Meaning |
|---|---|---|
| `server_timeout_s` | `10.0` | how long to wait for the action server to become available |

```bash
ros2 run my_action_pkg count_client 3 --ros-args -p server_timeout_s:=2.0
```

### YAML file

`config/count_server.yaml`:

```yaml
count_server:
  ros__parameters:
    count_delay_ms: 300
    startup_delay_ms: 200
    max_target: 50
```

This file is loaded by `action_demo.launch.py`. If you run the node manually,
you can also load it with:

```bash
ros2 run my_action_pkg count_server --ros-args \
  --params-file $(ros2 pkg prefix my_action_pkg)/share/my_action_pkg/config/count_server.yaml
```

Inspect from the CLI:

```bash
ros2 action list
ros2 action info /count_to
ros2 interface show my_interfaces/action/CountTo
ros2 action send_goal /count_to my_interfaces/action/CountTo "{target: 5}" --feedback
```

## Flow

```
Client                         Server
  | -- goal {target:10} --------> |
  | <------- goal accepted ----- |
  | <------- feedback 1 --------- |
  | <------- feedback 2 --------- |
  | <------- feedback 3 --------- |
  | -- cancel ------------------> |
  | <------- canceled {total:3} - |
```

## Key parts

Server (`src/count_server.cpp`):

- `handle_goal` → accept/reject the goal.
- `handle_cancel` → accept the cancel request.
- `handle_accepted` → run `execute()`.
- `execute()` → loop, send `publish_feedback()`, check `is_canceling()`,
  then call `succeed()` or `canceled()`.
- Parameters: `declare_parameter()` in the constructor, `get_parameter()`
  when used, and `add_on_set_parameters_callback()` for runtime validation.

### Executor & callback group

This server does **not** use a manual `std::thread`. Instead:

```cpp
callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
```

That callback group is then passed to `create_server(...)`, and `main()` uses:

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

Why `Reentrant`?

- `execute()` can take a long time (`sleep` per number).
- `execute()` is called directly from `handle_accepted`.
- With a `MutuallyExclusive` group, `handle_cancel` has to wait for
  `execute()` to finish → cancel is unresponsive.
- With `Reentrant` + `MultiThreadedExecutor`, `handle_cancel` can run on
  another thread while `execute()` is working.

If `main()` is switched to `rclcpp::spin()` (single-threaded), cancel is
blocked again as before, even though the group is `Reentrant`.

Client (`src/count_client.cpp`):

- `async_send_goal()` → send the goal, get a goal handle.
- `feedback_callback` → receive progress and optionally call `async_cancel_goal()`.
- `async_get_result()` → wait for the final result (`SUCCEEDED` / `CANCELED` / `ABORTED`).
