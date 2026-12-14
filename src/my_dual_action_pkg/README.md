# my_dual_action_pkg

Demo of **two different actions running concurrently**:

| Action | Type | Direction | Default delay |
| --- | --- | --- | --- |
| `/count_up` | `my_interfaces/action/CountTo` | counts up `1, 2, 3, ... target` | 200 ms |
| `/count_down` | `my_interfaces/action/CountDown` | counts down `start, start-1, ..., 1` | 700 ms |

A single server node has **two action servers**. A single client node sends
**two goals at once**, and both goals execute concurrently.

## Structure

```text
src/my_interfaces/action/
├── CountTo.action        # int32 target --- int32 total --- int32 current
└── CountDown.action      # int32 start  --- int32 total --- int32 current

src/my_dual_action_pkg/
├── src/
│   ├── dual_action_server.cpp
│   └── dual_action_client.cpp
├── launch/
│   └── dual_action_demo.launch.py
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Interface

`my_interfaces/action/CountTo.action`:

```text
int32 target
---
int32 total
---
int32 current
```

`my_interfaces/action/CountDown.action`:

```text
int32 start
---
int32 total
---
int32 current
```

Both are registered in `my_interfaces/CMakeLists.txt`:

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/AddTwoInts.srv"
  "action/CountTo.action"
  "action/CountDown.action"
)
```

## Server: 2 actions in 1 node

Key parts of `src/dual_action_server.cpp`:

```cpp
using CountUp = my_interfaces::action::CountTo;
using CountDown = my_interfaces::action::CountDown;

rclcpp_action::Server<CountUp>::SharedPtr up_server_;
rclcpp_action::Server<CountDown>::SharedPtr down_server_;
rclcpp::CallbackGroup::SharedPtr up_group_;
rclcpp::CallbackGroup::SharedPtr down_group_;
```

Two servers are created with different action names:

```cpp
up_server_ = rclcpp_action::create_server<CountUp>(
  this, "count_up", ..., up_group_);

down_server_ = rclcpp_action::create_server<CountDown>(
  this, "count_down", ..., down_group_);
```

Each one has 3 callbacks + 1 execute function:

| Action | goal | cancel | accepted | execute |
| --- | --- | --- | --- | --- |
| up | `handle_up_goal` | `handle_up_cancel` | `handle_up_accepted` | `execute_up` |
| down | `handle_down_goal` | `handle_down_cancel` | `handle_down_accepted` | `execute_down` |

`handle_accepted` calls `execute` directly (no manual `std::thread`):

```cpp
void handle_up_accepted(const std::shared_ptr<GHUp> goal_handle)
{
  execute_up(goal_handle);
}
```

So that both `execute` calls can run concurrently:

```cpp
up_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
down_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
```

`Reentrant` allows callbacks in the same group to overlap.
`MultiThreadedExecutor` provides the threads to actually run them.

> If the executor has only 1 thread, the two goals will **queue**, even if the
> group is `Reentrant`. If the group is `MutuallyExclusive`, one action can block
> the other.

## Client: send two goals at once

The client has two action clients:

```cpp
up_client_ = rclcpp_action::create_client<CountUp>(this, "count_up");
down_client_ = rclcpp_action::create_client<CountDown>(this, "count_down");
```

Both goals are then sent **before** waiting for results:

```cpp
void send_both_goals(int32_t up_target, int32_t down_start)
{
  pending_goals_ = 2;
  send_up_goal(up_target);
  send_down_goal(down_start);
}
```

Each goal uses `SendGoalOptions` with a `feedback_callback` and
`result_callback`. The `pending_goals_` counter is used to know when both
have finished:

```cpp
void goal_finished(const char * name)
{
  const int remaining = --pending_goals_;
  if (remaining == 0) {
    all_done_promise_.set_value();
  }
}
```

The `main` function needs only one thread:

```cpp
node->send_both_goals(up_target, down_start);
rclcpp::spin_until_future_complete(node, node->all_done_future());
```

What runs in parallel is the **execution on the server**. The client only
receives feedback from the two goals alternately.

## Server parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `up_delay_ms` | `200` | delay per number for `/count_up` (fast) |
| `down_delay_ms` | `700` | delay per number for `/count_down` (slow) |
| `startup_delay_ms` | `100` | delay before counting starts |
| `max_target` | `50` | limit for the `target` / `start` value |

Parameters are validated via `add_on_set_parameters_callback`:

```bash
ros2 param set /dual_action_server up_delay_ms 100
ros2 param set /dual_action_server max_target 10
```

## Build

```bash
cd ~/ros2_ws
make build PKGS="my_interfaces my_dual_action_pkg"
source install/setup.bash
```

## Run

Terminal 1:

```bash
ros2 run my_dual_action_pkg dual_action_server
```

Terminal 2:

```bash
ros2 run my_dual_action_pkg dual_action_client 8 8
```

Argument format:

```text
dual_action_client <up_target> <down_start>
```

Another example:

```bash
# UP counts quickly up to 20, DOWN counts slowly from 5
ros2 run my_dual_action_pkg dual_action_client 20 5
```

Via launch (server + client together):

```bash
ros2 launch my_dual_action_pkg dual_action_demo.launch.py \
  up_target:=8 down_start:=8 up_delay_ms:=200 down_delay_ms:=700
```

## Observed results

With `up_target=8`, `down_start=8`, `up_delay_ms=200`,
`down_delay_ms=700`:

```text
[UP]   feedback 1/8
[DOWN] feedback 8
[UP]   feedback 2/8
[UP]   feedback 3/8
[UP]   feedback 4/8
[DOWN] feedback 7
[UP]   feedback 5/8
[UP]   feedback 6/8
[UP]   feedback 7/8
[DOWN] feedback 6
[UP]   feedback 8/8
[UP]   RESULT: SUCCEEDED, total=8
[DOWN] feedback 5
[DOWN] feedback 4
[DOWN] feedback 3
[DOWN] feedback 2
[DOWN] feedback 1
[DOWN] RESULT: SUCCEEDED, total=8
```

What proves both run concurrently:

- `UP` and `DOWN` feedback **interleave** at the same time,
- `UP` is already `SUCCEEDED` while `DOWN` is still at 5,
- in the server log, the two `execute` calls are recorded on **different threads**.

Estimated timing:

| Time | UP (200 ms) | DOWN (700 ms) |
| --- | --- | --- |
| 0.0 s | feedback 1 | feedback 8 |
| 0.4 s | feedback 3 | feedback 8 (still) |
| 0.7 s | feedback 4 | feedback 7 |
| 1.6 s | feedback 8 + done | feedback 6 |
| 5.6 s | — | feedback 1 + done |

## Experiments

1. **Make it single-threaded** — change the server `main()` to:

   ```cpp
   rclcpp::spin(std::make_shared<DualActionServer>());
   ```

   The two goals will no longer be truly parallel; one `execute` blocks the other.

2. **Same group** — pass `up_group_` to the `count_down` server. With
   `MutuallyExclusive`, the second action waits for the first.

3. **Different delays** — try `down_delay_ms:=100` and `up_delay_ms:=1000`, then
   see which one finishes first.

4. **`max_target`** — send an `up_target` greater than `max_target`; the server
   rejects the goal and the client immediately logs `goal ditolak server`.

## Notes

- Two actions = two server objects, each with 3 callbacks + `execute`.
- Action names must be unique within a node (`count_up`, `count_down`).
- Action types may be the same or different; in this demo they are intentionally different.
- The number of callbacks/execute functions grows with the number of actions, but the pattern stays the same.
