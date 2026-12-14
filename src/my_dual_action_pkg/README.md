# my_dual_action_pkg

Demo **dua action berbeda yang berjalan bersamaan**:

| Action | Tipe | Arah | Delay default |
| --- | --- | --- | --- |
| `/count_up` | `my_interfaces/action/CountTo` | naik `1, 2, 3, ... target` | 200 ms |
| `/count_down` | `my_interfaces/action/CountDown` | turun `start, start-1, ..., 1` | 700 ms |

Satu node server punya **dua action server**. Satu node client mengirim
**dua goal sekaligus**, lalu kedua goal dieksekusi bersamaan.

## Struktur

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

Keduanya didaftarkan di `my_interfaces/CMakeLists.txt`:

```cmake
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/AddTwoInts.srv"
  "action/CountTo.action"
  "action/CountDown.action"
)
```

## Server: 2 action dalam 1 node

Bagian penting di `src/dual_action_server.cpp`:

```cpp
using CountUp = my_interfaces::action::CountTo;
using CountDown = my_interfaces::action::CountDown;

rclcpp_action::Server<CountUp>::SharedPtr up_server_;
rclcpp_action::Server<CountDown>::SharedPtr down_server_;
rclcpp::CallbackGroup::SharedPtr up_group_;
rclcpp::CallbackGroup::SharedPtr down_group_;
```

Dua server dibuat dengan nama action berbeda:

```cpp
up_server_ = rclcpp_action::create_server<CountUp>(
  this, "count_up", ..., up_group_);

down_server_ = rclcpp_action::create_server<CountDown>(
  this, "count_down", ..., down_group_);
```

Masing-masing punya 3 callback + 1 fungsi eksekusi:

| Action | goal | cancel | accepted | execute |
| --- | --- | --- | --- | --- |
| up | `handle_up_goal` | `handle_up_cancel` | `handle_up_accepted` | `execute_up` |
| down | `handle_down_goal` | `handle_down_cancel` | `handle_down_accepted` | `execute_down` |

`handle_accepted` memanggil `execute` langsung (tanpa `std::thread` manual):

```cpp
void handle_up_accepted(const std::shared_ptr<GHUp> goal_handle)
{
  execute_up(goal_handle);
}
```

Supaya dua `execute` bisa berjalan bersamaan:

```cpp
up_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
down_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);

rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
```

`Reentrant` membuat callback dalam group yang sama boleh tumpang tindih.
`MultiThreadedExecutor` menyediakan thread untuk benar-benar menjalankannya.

> Kalau executor hanya 1 thread, dua goal akan **antre**, walaupun group-nya
> `Reentrant`. Kalau group-nya `MutuallyExclusive`, satu action bisa menahan
> action lain.

## Client: kirim dua goal sekaligus

Client punya dua action client:

```cpp
up_client_ = rclcpp_action::create_client<CountUp>(this, "count_up");
down_client_ = rclcpp_action::create_client<CountDown>(this, "count_down");
```

Lalu kedua goal dikirim **sebelum** menunggu hasil:

```cpp
void send_both_goals(int32_t up_target, int32_t down_start)
{
  pending_goals_ = 2;
  send_up_goal(up_target);
  send_down_goal(down_start);
}
```

Setiap goal memakai `SendGoalOptions` dengan `feedback_callback` dan
`result_callback`. Penghitung `pending_goals_` dipakai untuk mengetahui kapan
keduanya selesai:

```cpp
void goal_finished(const char * name)
{
  const int remaining = --pending_goals_;
  if (remaining == 0) {
    all_done_promise_.set_value();
  }
}
```

Main-nya cukup satu thread:

```cpp
node->send_both_goals(up_target, down_start);
rclcpp::spin_until_future_complete(node, node->all_done_future());
```

Yang paralel adalah **eksekusi di server**. Client hanya menerima feedback dari
dua goal secara bergantian.

## Parameter server

| Parameter | Default | Arti |
| --- | --- | --- |
| `up_delay_ms` | `200` | jeda per angka untuk `/count_up` (cepat) |
| `down_delay_ms` | `700` | jeda per angka untuk `/count_down` (lambat) |
| `startup_delay_ms` | `100` | jeda sebelum mulai menghitung |
| `max_target` | `50` | batas nilai `target` / `start` |

Parameter divalidasi lewat `add_on_set_parameters_callback`:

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

Format argumen:

```text
dual_action_client <up_target> <down_start>
```

Contoh lain:

```bash
# UP cepat menghitung sampai 20, DOWN lambat dari 5
ros2 run my_dual_action_pkg dual_action_client 20 5
```

Lewat launch (server + client sekaligus):

```bash
ros2 launch my_dual_action_pkg dual_action_demo.launch.py \
  up_target:=8 down_start:=8 up_delay_ms:=200 down_delay_ms:=700
```

## Hasil yang terlihat

Dengan `up_target=8`, `down_start=8`, `up_delay_ms=200`,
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

Yang membuktikan keduanya berjalan bersamaan:

- feedback `UP` dan `DOWN` **selang-seling** di waktu yang sama,
- `UP` sudah `SUCCEEDED` ketika `DOWN` masih di angka 5,
- di log server, dua `execute` tercatat di **thread berbeda**.

Perkiraan waktu:

| Waktu | UP (200 ms) | DOWN (700 ms) |
| --- | --- | --- |
| 0.0 s | feedback 1 | feedback 8 |
| 0.4 s | feedback 3 | feedback 8 (masih) |
| 0.7 s | feedback 4 | feedback 7 |
| 1.6 s | feedback 8 + selesai | feedback 6 |
| 5.6 s | — | feedback 1 + selesai |

## Eksperimen

1. **Ubah jadi single-threaded** — ganti `main()` server menjadi:

   ```cpp
   rclcpp::spin(std::make_shared<DualActionServer>());
   ```

   Dua goal tidak akan benar-benar paralel; satu `execute` menahan yang lain.

2. **Group sama** — berikan `up_group_` ke server `count_down`. Dengan
   `MutuallyExclusive`, action kedua menunggu action pertama.

3. **Beda delay** — coba `down_delay_ms:=100` dan `up_delay_ms:=1000`, lalu
   lihat mana yang selesai duluan.

4. **`max_target`** — kirim `up_target` lebih besar dari `max_target`; server
   menolak goal dan client langsung mencatat `goal ditolak server`.

## Catatan

- Dua action = dua object server, masing-masing punya 3 callback + `execute`.
- Nama action harus unik dalam satu node (`count_up`, `count_down`).
- Tipe action boleh sama atau berbeda; di demo ini sengaja berbeda.
- Jumlah callback/execute bertambah seiring jumlah action, tetapi polanya sama.
