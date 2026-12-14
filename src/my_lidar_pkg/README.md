# my_lidar_pkg

Pipeline **point cloud ala LIDAR** dalam C++ (tanpa LIDAR fisik). Fokusnya:
memahami alur data dari `sensor_msgs/PointCloud2` sampai jadi **daftar obstacle**.

![LIDAR demo](docs/images/lidar_demo.gif)

*Top-down view: silinder abu-abu = benda solid (ground truth, diam). Titik warna = hit laser hasil raycast (hanya permukaan yang terlihat, diwarnai menurut tinggi `z`). Kotak hijau = obstacle hasil clustering/tracking (frame `world`, ID stabil). Robot kuning = pose sensor yang sedang bergerak.*

Karena tidak ada sensor asli, satu node membuat **LIDAR sintetis**, dan cara
kerjanya sengaja **ditiru dari LIDAR asli**: 360 x 16 sinar ditembakkan dari
sensor, lalu yang disimpan hanya **titik tumbukan terdekat** pada tiap sinar.
Konsekuensinya sama seperti sensor nyata:

- hanya permukaan yang **menghadap / terlihat** sensor yang terdeteksi;
- sisi belakang objek **tidak** terlihat (occlusion);
- objek yang tertutup objek lain **tidak** terlihat selama tertutup.

Scene default: **3 tabung solid yang diam**, sementara **robot bergerak
melingkar**. Jadi yang bergerak cuma sensornya — obstacle tetap di tempat, dan
laser hanya menembak permukaan yang terlihat. Tabung ketiga bisa dibuat
mengorbit dengan `moving_obstacle:=true`; robot bisa dihentikan dengan
`robot_angular_speed:=0.0`.

Publisher juga mempublish `/robot1/scene`: silinder transparan sebagai
**ground truth** (bentuk asli benda). Ini bukan data LIDAR — ini referensi
supaya jelas mana benda solid dan mana titik hasil laser.

Node juga mendemokan **TF integration** (cloud dipublish di frame sensor, diolah
di frame robot) dan **namespace** `/robot1`.

## Alur data

```text
                 scene dibuat di frame world (statis)
                              │
        tf world -> laser_frame (robot bergerak melingkar)
                              ▼
pointcloud_publisher      /robot1/points          frame = laser_frame (data laser)
        │                 /robot1/scene           frame = world (benda solid, ground truth)
        │
        ▼
pointcloud_filter         tf laser_frame -> base_link
        │  1. VoxelGrid         -> kurangi kepadatan titik
        │  2. PassThrough z      -> buang titik di luar jangkauan
        │  3. RANSAC plane      -> buang lantai
        │  4. Euclidean cluster -> kelompokkan obstacle
        ▼
   /robot1/points_filtered (PointXYZRGB, frame base_link)
   /robot1/obstacles       (MarkerArray kotak pembatas)
        ▼
      RViz (Fixed Frame: world)
```

## Struktur

```text
src/my_lidar_pkg/
├── src/
│   ├── pointcloud_publisher.cpp  # LIDAR sintetis -> /points
│   └── pointcloud_filter.cpp     # pipeline PCL -> /points_filtered, /obstacles
├── launch/
│   └── lidar_demo.launch.py
├── rviz/
│   └── lidar_demo.rviz
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Konsep pipeline

### Dari mana titiknya? — raycast, bukan gambar objek

Publisher tidak "menggambar" seluruh permukaan tabung. Untuk tiap pasangan
sudut horizontal (360) dan vertikal (16), ia menembakkan sinar dari origin
sensor dan menghitung tumbukan terdekat dengan lantai, dinding (opsional), dan
tabung. Titik hasilnya adalah `origin + arah * jarak`, lalu diberi noise jarak
kecil supaya terlihat seperti data sensor.

Karena tiap sinar hanya menyimpan **hit pertama**, permukaan yang membelakangi
sensor otomatis tidak pernah masuk cloud. Inilah yang membuat bentuknya
terlihat seperti sapuan LIDAR asli, bukan model 3D penuh.

### Benda solid vs data LIDAR

Analogi yang benar: **pasang benda solid di dunia, lalu LIDAR menembaki
permukaannya dan mengirim titik-titik tumbukan.** Itu persis yang dilakukan
publisher. Yang perlu dibedakan:

| Yang terlihat di RViz | Apa itu |
|---|---|
| silinder abu-abu transparan | **benda solid** (ground truth), diam di frame `world` |
| titik-titik berwarna | **data LIDAR**: hanya permukaan yang kena sinar |
| kotak rangka kawat + label `#0` | **hasil olahan** filter, bukan benda |

Jadi kalau titik-titiknya hanya menutupi sisi yang menghadap sensor, itu benar.
Kalau tampak "berputar" saat robot mengelilingi tabung, yang berubah adalah
**bagian permukaan yang terlihat**, bukan posisi tabung. Pusat tabung tetap.

Parameter penting publisher:

| Parameter | Default | Arti |
|---|---|---|
| `h_samples` / `v_samples` | 360 / 16 | resolusi horizontal / layer vertikal (`1` = LIDAR 2D) |
| `min_range` / `max_range` | 0.15 / 8.0 | jarak minimum (dead-zone) / maksimum |
| `min_pitch_deg` / `max_pitch_deg` | -15 / 15 | sudut vertikal sensor |
| `include_walls` | `false` | ikutkan 4 dinding ruangan |
| `moving_obstacle` | `false` | tabung ketiga mengorbit |
| `show_scene` | `true` | publish benda solid (ground truth) ke `/scene` |

### 2D atau 3D?

Yang membedakan bukan cuma "ada arah vertikal", tapi **jumlah layer**:

| | LIDAR 2D | LIDAR 3D |
|---|---|---|
| contoh | RPLIDAR, SICK TiM | Velodyne VLP-16, Ouster |
| sinar | 1 bidang horizontal | banyak layer vertikal |
| data | satu lingkaran titik | beberapa cincin bertumpuk |
| tinggi objek | tidak diketahui | diketahui (ada `z`) |
| pemakaian | navigasi lantai datar | SLAM 3D, deteksi obstacle, mapping |

Node ini default **3D**: `360 x 16` sinar, pitch -15°..+15° (= 5760 sinar,
mirip VLP-16). Kalau `v_samples:=1`, jadi **2D**: satu lapisan horizontal di
pitch 0°, hasilnya cuma satu lingkaran titik.

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py v_samples:=1
```

Bedanya juga terasa di pipeline: di 3D, RANSAC membuang lantai dan
PassThrough `z` membatasi ketinggian. Di 2D semua titik ada di satu bidang,
lantai tidak terlihat, dan tinggi objek tidak bisa diukur — kotak jadi datar.

### 0. TF integration — kenapa cloud harus di-transform

Di dunia nyata, driver LIDAR **selalu** mengirim data di frame sensornya
(`laser_frame`), bukan di `world`. Alasannya: sensor tidak tahu di mana dirinya
di dunia; dia hanya tahu jarak ke titik-titik di sekitarnya.

Jadi alurnya:

```text
LIDAR kirim titik relatif ke sensornya   -> frame laser_frame
pipeline butuh koordinat relatif ke robot -> frame base_link
```

Transformasi antar frame disediakan TF (`/tf`, `/tf_static`). Di sini TF tree-nya
berasal dari `my_tf_pkg`:

```text
world ──(static)──> odom ──(dinamis 30 Hz)──> base_link ──(static)──> laser_frame
```

- `world -> odom` statis,
- `odom -> base_link` dinamis: robot bergerak melingkar radius 1 m
  (0.5 rad/s); set `robot_angular_speed:=0.0` kalau ingin robot diam,
- `base_link -> laser_frame` statis: sensor terpasang di robot.

Kode transform-nya cuma beberapa baris:

```cpp
// Ambil TF pada waktu cloud. Idealnya publisher memberi stamp yang SAMA
// dengan TF yang dipakai saat membuat cloud (lihat catatan di bawah).
auto tf = tf_buffer_->lookupTransform(
  target_frame_, msg->header.frame_id, msg->header.stamp,
  tf2::durationFromSec(0.1));

sensor_msgs::msg::PointCloud2 out;
tf2::doTransform(*msg, out, tf);

// doTransform menimpa header dengan header transform. Pakai stamp TF yang
// benar-benar dipakai — jangan paksa stamp cloud lama, dan jangan pakai
// now(): stamp yang lebih baru dari TF bikin lookup berikutnya gagal.
out.header.stamp = tf.header.stamp;
out.header.frame_id = target_frame_;
```

Tracking id juga memakai stamp yang sama saat mencari `base_link -> world`,
supaya posisi objek di `world` konsisten dengan cloud yang sedang diproses.

> **Jebakan nyata:** publisher sempat memberi stamp `now()` padahal raycast-nya
> memakai TF terakhir yang usianya beberapa milidetik. Akibatnya stamp cloud
> selalu sedikit **di depan** TF. Filter dan RViz gagal lookup → kotak kedip
> dan kadang muncul di frame yang salah. Perbaikannya: stamp cloud = stamp TF
> yang dipakai (`tf.header.stamp`).

#### Buktinya data benar-benar di frame sensor

Cloud isinya ruangan **statis** di `world`. Kalau cloud dikirim di `laser_frame`,
maka dari sudut pandang sensor, ruangan itu tampak **bergeser** saat robot
bergerak. Centroid cloud di `laser_frame` jadi ≈ **posisi robot yang dinegasikan**:

```text
t=40.7 centroid laser_frame = (-0.313, +0.938) |centroid|=0.989   <- robot ~1 m dari origin
t=43.7 centroid laser_frame = (-0.304, +1.016) |centroid|=1.060
```

Kalau masih di `world`, centroid-nya akan selalu ≈ 0 karena ruangannya simetris.
Inilah cara paling cepat memverifikasi "data saya di frame mana?".

Di RViz (Fixed Frame `world`), cloud akan terlihat **diam menempel di ruangan**
sementara model robot bergerak melewatinya — sesuai fisika, karena ruangannya
memang diam.

### 1. VoxelGrid — turunkan kepadatan

Membagi ruang jadi kubus kecil (`voxel_size`), lalu wakili tiap kubus dengan
satu titik. Efeknya: jumlah titik turun drastis, bentuk tetap.

```text
sebelum: 3445 titik
sesudah: ~1800 titik (leaf 5 cm)
```

Di LIDAR asli (ratusan ribu titik/detik), langkah ini **wajib** supaya
pemrosesan cepat.

### 2. PassThrough — batasi ketinggian

Buang titik di luar rentang `z_min .. z_max`:

```text
z < 0.03  -> di bawah lantai / noise
z > 2.0   -> plafon / jauh
```

### 3. RANSAC — buang lantai

Mencari **bidang datar dominan** (`SACMODEL_PLANE`). Bidang yang ketemu dianggap
lantai, lalu titiknya dibuang. Sisanya = obstacle.

```text
titik obstacle = semua titik KECUALI inlier bidang
```

Ada **dua pengaman**, dan yang kedua sempat jadi bug nyata:

1. Kalau normal bidang tidak mendekati sumbu z (`|nz| < 0.8`), berarti RANSAC
   menemukan **dinding**, bukan lantai.
2. Kalau bidangnya horizontal tapi **tingginya jauh dari 0** (`|mean_z| > 0.15`),
   itu bukan lantai. Ini penting karena **cincin atas tabung juga horizontal**:
   satu cincin tabung (48 titik) adalah bidang datar yang sah. Dulu RANSAC
   memilih cincin itu, membuangnya, lalu tabung terbelah dua → jumlah cluster
   naik-turun 3↔4 dan kotak terlihat berkedip.

Dalam kasus bukan-lantai, dipakai fallback `PassThrough z > 0.10`.

### 4. Euclidean clustering — kelompokkan obstacle

Titik yang berdekatan (jarak < `cluster_tolerance`) dikelompokkan jadi satu
objek. Hasilnya `std::vector<pcl::PointIndices>`, tiap elemen = satu obstacle.

Parameter penting:

| Parameter | Arti |
|---|---|
| `cluster_tolerance` | jarak maksimum antar titik dalam satu objek |
| `cluster_min_size` | minimal titik supaya dianggap objek (buang noise) |
| `cluster_max_size` | maksimal titik (buang objek raksasa) |

### 5. Fit lingkaran — cari pusat objek sebenarnya

Ini bagian yang bikin kotak **tidak goyang** padahal robot berputar.

LIDAR hanya melihat sisi tabung yang menghadap sensor. Centroid dari
"setengah tabung" itu selalu tertarik ke arah sensor — untuk tabung radius
30 cm, bias-nya bisa **~25 cm**. Kalau kotak memakai centroid, pusat kotak
tampak mengorbit mengelilingi tabung asli saat robot berkeliling.

Solusinya: untuk cluster kecil/kompak, titik-titiknya di-fit ke sebuah
lingkaran (metode **Kasa**, least squares). Pusat lingkaran hasil fit adalah
pusat tabung yang sebenarnya, dan diameternya dipakai sebagai ukuran kotak.
Untuk dinding/objek panjang, fit ditolak (radius atau residual tidak masuk
akal) dan pipeline kembali memakai AABB biasa.

```text
centroid titik terlihat : bias ~25 cm ke arah sensor
pusat hasil circle fit : meleset ~1-2 cm dari pusat asli
```

## Kotak vs titik: dua hal yang berbeda

Ini yang sering bikin bingung saat lihat RViz:

| Yang terlihat | Apa sebenarnya |
|---|---|
| **Tabung dari titik-titik** | data asli LIDAR. Tabung = permukaan silinder. LIDAR hanya bisa melihat **permukaan**, bukan isi benda |
| **Kotak (rangka kawat)** | **bukan benda**, bukan bagian dari scene. Ini kotak anotasi yang dihitung dari titik-titik: pusat + ukuran (untuk tabung, pusat & diameter dari fit lingkaran) |
| **Label `#0`, `#1`, `#2`** | id objek. Bukti bahwa id menempel pada objek, bukan pada urutan cluster |

Jadi kotak selalu **membungkus** tabung karena dia memang dibuat dari titik-titik
itu. Kalau kotaknya dimatikan, kamu hanya melihat data asli LIDAR:

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py --ros-args \
  -r __node:=pointcloud_filter -p show_boxes:=false
```

## Kenapa kotak tidak kelap-kelip / goyang

Beberapa bug nyata yang sempat muncul, dan perbaikannya:

| Masalah | Penyebab | Perbaikan |
|---|---|---|
| Warna lompat antar objek | `id` marker = **urutan cluster**, dan urutan berubah tiap frame | objek dilacak: `id` diberikan dari **jarak pusat** ke track sebelumnya |
| Kotak hilang lalu muncul | tiap frame kirim `DELETEALL` dulu | hapus hanya id yang benar-benar hilang (`DELETE` per id), `lifetime = 0` |
| Ukuran kotak berdenyut | kuantisasi `VoxelGrid` (leaf 5 cm) | ukuran kotak dihaluskan (EMA) |
| **Semua kotak berkedip** | cloud di-stamp `now()`, beberapa ms **di depan TF**. Lookup TF di stamp itu gagal → marker kadang tidak bisa ditransform RViz | cloud di-stamp dengan **stamp TF yang dipakai raycast**, bukan `now()` |
| **Kotak bergerak sendiri** | centroid "setengah tabung" bias ~25 cm ke arah sensor; AABB di `base_link` ikut berputar bersama robot | fit lingkaran + marker dipublish di frame **`world`** + EMA |
| Kotak hilang saat objek terhalang | track langsung dihapus | `max_missed_frames = 50` (5 detik), id dipakai lagi saat objek muncul |

Hasilnya (robot berputar 0.5 rad/s, tabung ketiga bergerak aktif):

```text
jumlah kotak        : 3 di setiap frame (kadang 2 saat satu objek benar-benar terhalang)
id                  : hanya 0, 1, 2 selama 60 frame
error pusat kotak   : ~1-2 cm rata-rata untuk tabung diam (sebelumnya ~30 cm)
ukuran kotak        : ~0.50 m & ~0.60 m sesuai diameter asli
warning TF / blink  : 0 extrapolation error
```

Satu hal yang **boleh** berubah: kalau tabung yang bergerak menutupi tabung
lain, kotak objek yang tertutup memang bisa hilang sesaat. Itu bukan bug —
sensor memang tidak melihatnya. Id-nya tetap dipertahankan supaya tidak
berganti warna saat muncul lagi.

Pencocokan id ini sebenarnya adalah **awal dari object tracking**: kalau nanti
ditambah prediksi gerak (Kalman filter), inilah fondasinya.

## Namespace & remapping

Semua node dijalankan di namespace `robot1`, jadi topic-nya otomatis ber-prefix:

```text
/robot1/points
/robot1/points_filtered
/robot1/obstacles
```

Di launch cukup satu argumen:

```python
Node(
    package='my_lidar_pkg',
    executable='pointcloud_filter',
    namespace='robot1',
    ...
)
```

Ini penting untuk **multi-robot**: robot kedua cukup `namespace='robot2'`,
dan `/robot2/points` tidak akan bertabrakan dengan `/robot1/points`.

Remapping juga bisa lewat CLI, misalnya untuk menjalankan dua filter sekaligus
dengan nama topic berbeda:

```bash
ros2 run my_lidar_pkg pointcloud_filter --ros-args -r points:=/robot1/points_remapped
```

## Output

| Topic | Tipe | Frame | Isi |
|---|---|---|---|
| `/robot1/points` | `sensor_msgs/PointCloud2` | `laser_frame` | cloud mentah dari LIDAR sintetis |
| `/robot1/points_filtered` | `sensor_msgs/PointCloud2` | `base_link` | obstacle, warna beda per cluster |
| `/robot1/obstacles` | `visualization_msgs/MarkerArray` | `base_link` | rangka kawat kotak pembatas + label id per obstacle |

Semua topic pakai **`rclcpp::SensorDataQoS()`** = `best_effort`, depth 5.
Itu QoS standar untuk data sensor: lebih baik kehilangan beberapa frame
daripada tertahan menunggu.

## Build & jalankan

```bash
cd ~/ros2_ws
make build PKGS="my_lidar_pkg"
source install/setup.bash
ros2 launch my_lidar_pkg lidar_demo.launch.py
```

Launch ini otomatis meng-include `my_tf_pkg/launch/tf_demo.launch.py`
(versi `use_rviz:=false`) supaya TF tree `world -> odom -> base_link ->
laser_frame` tersedia. Jadi kamu tidak perlu menjalankan TF demo terpisah.

Tanpa RViz:

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py use_rviz:=false
```

Kalau ingin mematikan gerak robot (sensor diam di tempat):

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py robot_angular_speed:=0.0
```

## Hasil tes

```text
topic                     : /robot1/points, /robot1/points_filtered, /robot1/obstacles
frame /robot1/points      : laser_frame
frame /robot1/points_filtered : base_link
frame /robot1/obstacles   : world (kotak tidak ikut berputar bersama robot)
/robot1/points            : ~10 Hz
titik mentah              : ~3000 (5760 sinar, sisanya tidak kena apa-apa)
setelah filter            : ~220-340
cluster                   : 2-3 (3 = normal; 2 saat satu objek terhalang)
marker /robot1/obstacles  : id 0/1/2 tetap (tabung bergerak tetap pegang id-nya)
titik sisi belakang tabung: 0  (bukti occlusion seperti LIDAR asli)
warning TF                : 0
```

Catatan: jumlah cluster boleh sesekali jadi 2. Itu **bukan bug** — tabung yang
bergerak kadang menutupi tabung diam dari sudut pandang sensor, persis seperti
LIDAR sungguhan. Id objek tetap dipertahankan (toleransi `max_missed_frames`)
supaya tidak ganti-ganti warna hanya karena terhalang sesaat.

## Coba sendiri

```bash
# lihat frekuensi (namespace!)
ros2 topic hz /robot1/points

# frame cloud mentah vs hasil filter
ros2 topic echo /robot1/points --once --field header
ros2 topic echo /robot1/points_filtered --once --field header

# jumlah marker
ros2 topic echo /robot1/obstacles --once | grep -c "ns: obstacles"

# bukti id menempel pada objek (lihat text #0 #1 #2 stabil)
ros2 topic echo /robot1/obstacles --once | grep -E "^\s+text:|^\s+id:"

# lihat TF robot bergerak
ros2 run tf2_ros tf2_echo world laser_frame
```

Ubah parameter lewat launch (contoh: cluster lebih longgar):

```bash
ros2 launch my_lidar_pkg lidar_demo.launch.py --ros-args \
  -r __node:=pointcloud_filter -p cluster_tolerance:=0.3
```

Atau ubah di `launch/lidar_demo.launch.py`.

## Kenapa ini penting untuk JD

JD meminta "mengolah data LIDAR point cloud". Skill yang dilatih di sini
adalah inti pekerjaannya:

| Yang dilatih | Dipakai di kerja |
|---|---|
| `sensor_msgs/PointCloud2` | semua driver LIDAR |
| VoxelGrid / PassThrough | preprocessing standar |
| RANSAC ground removal | memisahkan lantai vs obstacle |
| Euclidean clustering | deteksi objek/rintangan |
| **`tf2_sensor_msgs::doTransform`** | **data sensor selalu di frame sensor** |
| **namespace** | **satu sistem banyak robot/sensor** |
| QoS `best_effort` | data sensor real-time |
| MarkerArray | visualisasi hasil untuk tim lain |

## Langkah berikutnya

1. **rosbag2**: rekam `/robot1/points` + `/tf`, putar ulang sambil tuning
   parameter tanpa menjalankan simulator.
2. **Kamera + cv_bridge**: proyeksikan point cloud ke image.
3. **rosbridge + dashboard web**: tampilkan jumlah obstacle & stream di browser.
4. **Testing**: gtest untuk fungsi clustering, launch_test untuk topic.

## Error umum

| Gejala | Penyebab |
|---|---|
| cloud kosong / hanya lantai | `z_min`/`z_max` salah, atau RANSAC membuang semuanya |
| cluster 1 raksasa | `cluster_tolerance` terlalu besar |
| banyak cluster kecil | `cluster_min_size` terlalu kecil |
| RViz error `No transform from [laser_frame]` | `my_tf_pkg` tidak jalan / namespace salah |
| cloud tidak tampil di RViz | header stamp 0 (efek `doTransform`) — kembalikan stamp asli |
| **kotak kelap-kelip / warna lompat** | `id` dari urutan cluster + `DELETEALL` tiap frame + ukuran berdenyut |
| **jumlah cluster naik-turun** | RANSAC membuang cincin horizontal obstacle (dianggap lantai) — cek `mean_z` inlier |
| **RViz tidak muncul sama sekali** | `launch_arguments` di `IncludeLaunchDescription` bersifat **global**, jadi `use_rviz:=false` untuk TF demo ikut mematikan RViz kita — bungkus include dengan `GroupAction(scoped=True)` |
| semua titik menumpuk di origin | cloud masih di `world`, bukan `laser_frame` |
| `tf2_sensor_msgs has not been declared` | `doTransform` ada di namespace `tf2`, bukan `tf2_sensor_msgs` |
| compile lama | PCL template; build pertama memang berat |
| `pcl_conversions` tidak ketemu | `find_package(pcl_conversions REQUIRED)` belum ada |
