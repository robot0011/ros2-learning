# my_lifecycle_pkg

Demo **lifecycle node** (`rclcpp_lifecycle`): node tidak langsung hidup, tapi
punya state yang dikontrol dan tiap transisi punya callback sendiri.

## Kenapa lifecycle?

Node biasa langsung "kerja" begitu dijalankan. Di robot nyata itu berisiko:

```text
sensor belum siap  →  node sudah publish sampah
kalibrasi belum     →  robot sudah disuruh gerak
mau maintenance     →  harus restart, proses lain ikut mati
```

Lifecycle memecahnya jadi state yang jelas dan bisa diatur dari luar.

## State machine

```text
              configure                activate
unconfigured ──────────> inactive ─────────────> active
     ^                      ^   │                    │
     │      cleanup         │   └──── deactivate <───┘
     └──────────────────────┘
```

| State | Arti |
|---|---|
| `unconfigured` | awal; belum punya resource |
| `inactive` | resource siap, tapi belum bekerja |
| `active` | sedang bekerja (publish/olah data) |
| `finalized` | sudah dimatikan, tidak bisa diaktifkan lagi |

| Transisi | Callback |
|---|---|
| configure | `on_configure` — buka device, siapkan publisher |
| activate | `on_activate` — mulai kerja |
| deactivate | `on_deactivate` — berhenti kerja |
| cleanup | `on_cleanup` — lepas resource |
| shutdown | `on_shutdown` — matikan |

## Struktur

```text
src/my_lifecycle_pkg/
├── src/
│   ├── lifecycle_counter.cpp   # lifecycle node + publisher /count
│   └── state_monitor.cpp       # node biasa: pantau /count + transition_event
├── launch/
│   ├── lifecycle_demo.launch.py      # manual (via CLI)
│   └── lifecycle_autostart.launch.py # launch yang menggerakkan state
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Bagian penting di kode

### 1. Turunan `LifecycleNode`

```cpp
class LifecycleCounter : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit LifecycleCounter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : rclcpp_lifecycle::LifecycleNode("lifecycle_counter", options)
  {}
};
```

### 2. Callback transisi

```cpp
using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
{
  publisher_ = create_publisher<std_msgs::msg::Int32>("count", 10);
  return CallbackReturn::SUCCESS;
}
```

Return `SUCCESS` / `FAILURE` / `ERROR` menentukan transisi berhasil atau tidak.

### 3. Publisher lifecycle

`create_publisher` pada `LifecycleNode` otomatis mengembalikan
**`LifecyclePublisher`**. Bedanya dengan publisher biasa:

```text
state active   → publish benar-benar terkirim
state inactive → publish DIPANGGIL tapi pesannya dibuang
```

**Penting (Lyrical):** di versi ini publisher lifecycle **tidak aktif
otomatis**. Kalau lupa, muncul warning:

```text
[LifecyclePublisher]: Trying to publish message on the topic '/count',
but the publisher is not activated
```

Maka aktifkan/nonaktifkan manual di callback:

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

### 4. Eksekusi

`LifecycleNode` bukan `rclcpp::Node`, jadi `rclcpp::spin(node)` tidak bisa.
Pakai executor dengan `get_node_base_interface()`:

```cpp
rclcpp::executors::SingleThreadedExecutor executor;
executor.add_node(node->get_node_base_interface());
executor.spin();
```

## Build & jalankan

```bash
cd ~/ros2_ws
make build PKGS="my_lifecycle_pkg"
source install/setup.bash
```

### Demo manual

```bash
ros2 launch my_lifecycle_pkg lifecycle_demo.launch.py
```

Node sengaja dibiarkan **`unconfigured`**. Dari terminal lain:

```bash
ros2 lifecycle get /lifecycle_counter        # unconfigured [1]
ros2 lifecycle set /lifecycle_counter configure
ros2 lifecycle set /lifecycle_counter activate
ros2 lifecycle set /lifecycle_counter deactivate
ros2 lifecycle set /lifecycle_counter cleanup
```

Lihat `/count` di terminal lain:

```bash
ros2 topic echo /count
```

### Demo auto-start

```bash
ros2 launch my_lifecycle_pkg lifecycle_autostart.launch.py
```

Launch file yang menggerakkan state:

```text
proses start → configure → inactive → activate → active
```

Caranya:

```python
RegisterEventHandler(OnProcessStart(target_action=lc_node, on_start=[configure]))
RegisterEventHandler(OnStateTransition(
    target_lifecycle_node=lc_node,
    start_state='configuring', goal_state='inactive',
    entities=[activate]))
```

## Hasil yang diharapkan

| Aksi | `ros2 lifecycle get` | `/count` |
|---|---|---|
| baru start | `unconfigured` | tidak ada |
| configure | `inactive` | tidak ada |
| activate | `active` | mengalir |
| deactivate | `inactive` | berhenti |
| activate lagi | `active` | mengalir lagi |
| deactivate → cleanup | `unconfigured` | tidak ada |
| shutdown | `finalized` | tidak ada |

## Melihat transisi

Lifecycle node otomatis mempublish topic:

```text
/lifecycle_counter/transition_event
```

`state_monitor` berlangganan ke situ dan mencetak:

```text
TRANSISI: unconfigured -> inactive  (configure)
TRANSISI: inactive -> active        (activate)
```

Manual:

```bash
ros2 topic echo /lifecycle_counter/transition_event
```

## Kapan pakai lifecycle?

Dipakai langsung di ekosistem nyata:

| Sistem | Contoh |
|---|---|
| Nav2 | semua node navigasi lifecycle |
| ros2_control | controller lifecycle |
| driver sensor | configure → activate |
| manajemen robot | start/stop aman tanpa restart |

Kurang cocok kalau node sangat sederhana dan tidak perlu dinyalakan/dimatikan.

## Error umum

| Gejala | Penyebab |
|---|---|
| `ros2 lifecycle set ...` → error | transisi tidak valid dari state sekarang (mis. `cleanup` saat `active`) |
| warning `publisher is not activated` | lupa `publisher_->on_activate()` di `on_activate` |
| `/count` kosong walau `active` | publisher belum di-`on_activate()` |
| `rclcpp::spin(node)` tidak compile | `LifecycleNode` butuh executor + `get_node_base_interface()` |
| transisi balik ke state awal | callback mengembalikan `FAILURE`/`ERROR` |
| `transition_event` tidak ada | node belum dibuat / nama salah |

Urutan yang valid saat mau `cleanup` dari `active`:

```text
active --deactivate--> inactive --cleanup--> unconfigured
```

Tidak bisa langsung `active --cleanup-->`. Ini memang aturan state machine-nya.

## Selanjutnya

- Gabungkan **composition + lifecycle**: lifecycle node di-load ke container.
- **rosbag2 + testing**.
- **Namespace & remapping**.
