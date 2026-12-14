# my_timer_pkg

A **timer + executor + callback group** demo in ROS 2 (C++).

The goal: show when callbacks may run **in parallel** and when they must
**wait for each other**.

## Key concepts

| Term | Meaning |
| --- | --- |
| **Timer** | Periodic callback scheduler (`create_wall_timer`) |
| **Executor** | The engine that runs callbacks. Default: single-threaded |
| **MultiThreadedExecutor** | An executor with multiple threads |
| **Callback group** | Rules for which callbacks may run at the same time |
| **MutuallyExclusive** | Callbacks in the same group may not overlap |
| **Reentrant** | Callbacks in the same group may run at the same time |

This node has 2 timers:

- `fast` → every 500 ms
- `slow` → every 1000 ms

Each callback "works" for `busy_ms` (default 700 ms). Because 700 ms is longer
than the `fast` period (500 ms), it becomes visible whether the timers wait for
each other or not.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `fast_period_ms` | `500` | period of the fast timer |
| `slow_period_ms` | `1000` | period of the slow timer |
| `busy_ms` | `700` | how long the callback "works" |
| `separate_groups` | `true` | `true` = separate groups, `false` = same group |

Parameters are read **on every callback**, so `busy_ms` can be changed while the
node is running:

```bash
ros2 param set /timer_demo busy_ms 100
```

## Build

```bash
cd ~/ros2_ws
make build PKGS=my_timer_pkg
source install/setup.bash
```

## Run

**Separate** groups (may run in parallel):

```bash
ros2 run my_timer_pkg timer_demo
```

**Same** group (callbacks wait for each other):

```bash
ros2 run my_timer_pkg timer_demo --ros-args -p separate_groups:=false
```

Via launch:

```bash
ros2 launch my_timer_pkg timer_demo.launch.py separate_groups:=false busy_ms:=400
```

## Observed results

### Same group → never overlaps

```text
[fast] START  (thread ...)
[fast] SELESAI (thread ...)
[slow] START  (thread ...)
[slow] SELESAI (thread ...)
[fast] START  ...
```

`slow` **waits** for `fast` to finish, even though the executor has multiple
threads. The result is timer drift: callbacks do not run on time.

### Separate groups → may overlap

```text
[fast] START  (thread A)
[slow] START  (thread B)     <-- starts while fast is still working
[fast] SELESAI (thread A)
[slow] SELESAI (thread B)
```

The two callbacks run on **different threads** at the same time.

## Why does this happen?

`SingleThreadedExecutor` has only 1 thread → all callbacks queue up, regardless
of callback group.

`MultiThreadedExecutor` has multiple threads, but the **callback group**
determines whether overlap is allowed:

- `MutuallyExclusive` + same group → protected, not reentrant
- `MutuallyExclusive` + different groups → may run in parallel
- `Reentrant` → may run in parallel even within the same group

So parallelism requires **two conditions**:

1. the executor has more than one thread,
2. the callbacks are not protected by the same group.

## Relation to the action server

In `my_action_pkg`, `execute()` is run through a manual `std::thread` because
that example uses plain `rclcpp::spin()` (single-threaded).

The ROS-native pattern:

- use `MultiThreadedExecutor`,
- put the action callbacks in an appropriate callback group,
- or use `Reentrant` if you really want callbacks to run at the same time.

Without that, a long-running callback blocks the other callbacks — exactly like
the "same group" mode in this demo.
