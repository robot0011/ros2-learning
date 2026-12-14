# my_action_pkg

Contoh **action server & client** ROS 2 (C++) memakai action custom
`my_interfaces/action/CountTo`.

## Definisi action

Urutan bagian di file `.action` adalah **goal → result → feedback**:

```
int32 target      # goal    : hitung dari 1 sampai target
---
int32 total       # result  : total yang berhasil dihitung
---
int32 current     # feedback: angka yang sedang diproses
```

Beda dengan service, action bisa:

- mengirim **feedback** berkali-kali selama tugas berjalan,
- **dibatalkan** di tengah jalan,
- punya **result** di akhir.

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

Terminal 2 — client (hitung sampai 10, selesai normal):

```bash
ros2 run my_action_pkg count_client 10
```

Client dengan cancel setelah feedback ke-4:

```bash
ros2 run my_action_pkg count_client 10 4
```

Atau lewat launch (parameter dibaca dari `config/*.yaml`):

```bash
ros2 launch my_action_pkg action_demo.launch.py target:=10 cancel_after:=4
```

## Parameter

### Server (`count_server`)

| Parameter | Default | Arti |
|---|---|---|
| `count_delay_ms` | `500` | jeda per angka (makin kecil makin cepat) |
| `startup_delay_ms` | `200` | jeda sebelum feedback pertama |
| `max_target` | `100` | target maksimum yang diterima; di atas ini ditolak |

Ubah saat menjalankan:

```bash
ros2 run my_action_pkg count_server --ros-args \
  -p count_delay_ms:=200 -p max_target:=20
```

Ubah saat node sudah jalan:

```bash
ros2 param list /count_server
ros2 param get /count_server count_delay_ms
ros2 param set /count_server count_delay_ms 1000
ros2 param set /count_server max_target 5
```

Nilai tidak valid akan ditolak (lewat `add_on_set_parameters_callback`):

```bash
$ ros2 param set /count_server count_delay_ms -5
Setting parameter failed: count_delay_ms must be >= 0
```

### Client (`count_client`)

| Parameter | Default | Arti |
|---|---|---|
| `server_timeout_s` | `10.0` | lama menunggu action server tersedia |

```bash
ros2 run my_action_pkg count_client 3 --ros-args -p server_timeout_s:=2.0
```

### File YAML

`config/count_server.yaml`:

```yaml
count_server:
  ros__parameters:
    count_delay_ms: 300
    startup_delay_ms: 200
    max_target: 50
```

File ini dimuat oleh `action_demo.launch.py`. Kalau node dijalankan manual,
bisa juga dimuat dengan:

```bash
ros2 run my_action_pkg count_server --ros-args \
  --params-file $(ros2 pkg prefix my_action_pkg)/share/my_action_pkg/config/count_server.yaml
```

Cek dari CLI:

```bash
ros2 action list
ros2 action info /count_to
ros2 interface show my_interfaces/action/CountTo
ros2 action send_goal /count_to my_interfaces/action/CountTo "{target: 5}" --feedback
```

## Alur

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

## Bagian penting

Server (`src/count_server.cpp`):

- `handle_goal` → terima/tolak goal.
- `handle_cancel` → terima permintaan cancel.
- `handle_accepted` → jalankan `execute()`.
- `execute()` → loop, kirim `publish_feedback()`, cek `is_canceling()`,
  lalu `succeed()` atau `canceled()`.
- Parameter: `declare_parameter()` di constructor, `get_parameter()` saat
  dipakai, dan `add_on_set_parameters_callback()` untuk validasi runtime.

### Executor & callback group

Server ini **tidak** memakai `std::thread` manual. Sebagai gantinya:

```cpp
callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
```

lalu callback group itu diberikan ke `create_server(...)`, dan `main()` memakai:

```cpp
rclcpp::executors::MultiThreadedExecutor executor;
executor.add_node(node);
executor.spin();
```

Kenapa `Reentrant`?

- `execute()` bisa lama (`sleep` per angka).
- `execute()` dijalankan langsung dari `handle_accepted`.
- Dengan group `MutuallyExclusive`, `handle_cancel` harus menunggu
  `execute()` selesai → cancel tidak responsif.
- Dengan `Reentrant` + `MultiThreadedExecutor`, `handle_cancel` bisa
  berjalan di thread lain selagi `execute()` bekerja.

Kalau `main()` diganti ke `rclcpp::spin()` (single-threaded), cancel akan
tertahan seperti semula, walaupun group-nya `Reentrant`.

Client (`src/count_client.cpp`):

- `async_send_goal()` → kirim goal, dapat goal handle.
- `feedback_callback` → terima progress, bisa memanggil `async_cancel_goal()`.
- `async_get_result()` → tunggu hasil akhir (`SUCCEEDED` / `CANCELED` / `ABORTED`).
