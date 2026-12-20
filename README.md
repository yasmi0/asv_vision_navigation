# ASV Vision Navigation 

Program navigasi otonom untuk **Autonomous Surface Vehicle (ASV)**

Robot bernavigasi **hanya dengan kamera dan odometri**. Tidak ada GPS, tidak memakai ground truth Gazebo, dan tidak ada koordinat waypoint tetap. Semua titik tujuan (tengah gerbang, titik orbit, titik parkir) dihitung dari apa yang dilihat kamera.

---

## Daftar isi

1. [Demo](#1-demo)
2. [Misi robot](#2-misi-robot)
3. [Cara kerja singkat](#3-cara-kerja-singkat)
4. [Struktur repositori](#4-struktur-repositori)
5. [Penjelasan tiap file](#5-penjelasan-tiap-file)
6. [Alur state machine](#6-alur-state-machine)
7. [Instalasi, build, dan menjalankan](#7-instalasi-build-dan-menjalankan)
8. [Konfigurasi (`config.py`)](#8-konfigurasi-configpy)
9. [Keluaran program](#9-keluaran-program)
10. [Pemecahan masalah](#10-pemecahan-masalah)

---

## 1. Demo

> Semua gambar dan video disimpan di folder `docs/media/`. Lihat [cara menambah media](#cara-menambah-gambar-dan-video-untuk-pembuat-readme).

### 1.1 Pergerakan robot di Gazebo

![Robot bergerak di Gazebo](docs/media/gazebo_run.gif)

Video penuh: [docs/media/gazebo_run.mp4](docs/media/gazebo_run.mp4)

### 1.2 Tampilan kamera robot (dengan kotak deteksi)

![Tangkapan layar kamera robot](docs/media/camera_view.png)

Kotak tebal = bola gerbang merah/hijau, kotak tipis = balok/bola/piringan, garis putus = dinding, angka = jarak perkiraan (meter). Penjelasan lengkap di [bagian 10](#10-jendela-debug-kamera).

### 1.3 Visualisasi di RViz

![Robot di RViz](docs/media/rviz_run.gif)

Video penuh: [docs/media/rviz_run.mp4](docs/media/rviz_run.mp4)

### 1.4 Hasil foto balok biru dan hijau

Dua foto ini dihasilkan otomatis oleh robot saat sudah tepat di depan balok (jarak foto 0,55 m, tegak lurus balok).

| Foto balok **biru** | Foto balok **hijau** |
|---|---|
| ![Foto balok biru](docs/media/foto_biru.png) | ![Foto balok hijau](docs/media/foto_hijau.png) |

---

## 2. Misi robot

Robot harus menyelesaikan empat tahap secara berurutan, sepenuhnya otomatis:

| Tahap | Tugas | Syarat selesai |
|---|---|---|
| **1. Gerbang** | Melewati **10 gerbang**. Satu gerbang = sepasang bola, **merah** dan **hijau**. Robot harus lewat di antara keduanya tanpa menyentuh bola. | 10 gerbang terhitung lewat |
| **2. Balok biru** | Mencari balok biru, mendekat, berhenti di jarak foto, lalu **memotretnya**. Setelah itu robot **mengitari balok biru** dan berpindah ke sisi belakangnya. | `foto_biru.png` tersimpan, orbit selesai |
| **3. Balok hijau** | Mencari balok hijau, mendekat, lalu **memotretnya**. | `foto_hijau.png` tersimpan |
| **4. Finish** | Mencari **3 bola biru** (finish), lalu **parkir** di antaranya (tegak lurus garis bola, jarak 0,28 m dari bola tengah bila tiga bola segaris) dan meluruskan arah. | Robot berhenti dan misi `done` |

Aturan yang dipegang kode:
- Posisi robot dari **odometri** (`/asv_robot/odom`), bukan ground truth.
- Posisi objek dari **kamera**, dihitung dengan geometri kamera (tinggi kamera, sudut pandang, horizon).
- `START_POSE` hanya dipakai untuk mengubah odometri (relatif titik spawn) menjadi koordinat dunia.

---

## 3. Cara kerja singkat

```
Kamera ──► vision.py ──► blob merah/hijau (untuk gerbang)
                    └──► bentuk biru/hijau/piringan/dinding (untuk misi kubus)

Odometri ──► main.py ──► pose (x, y, yaw) dunia

                  mission.py
        ┌────────────┴─────────────┐
   gate_nav.py                cube_mission.py
 (fase gerbang)          (fase foto, orbit, finish, parkir)
        └────────────┬─────────────┘
                  (v, w, event)
                     │
                     ▼
        /cmd_vel  +  simpan foto bila event = photo_*
```

**Fase gerbang** memakai pola *Perceive → Localize → Plan → Navigate*:
1. **Perceive**: bola merah/hijau dideteksi warna, lalu dihitung posisi dunianya dari baris piksel dasar bola.
2. **Localize**: posisi bola disimpan di peta (digabung beberapa frame, bola "hantu" akibat drift odometri dibuang).
3. **Plan**: pasangan merah-hijau diambil sebagai gerbang. Tujuan = titik tengah. Jalur memakai kurva Hermite, atau A* bila kurva menabrak.
4. **Navigate**: pure pursuit mengikuti jalur, ditambah lapisan pengaman (anti-tabrak, merayap saat berputar, anti-macet).

**Fase kubus** memakai state machine dengan 12 state (lihat [bagian 6](#6-alur-state-machine)).

---

## 4. Struktur repositori

```
asv_vision_navigation/
├── README.md                        # dokumen ini
├── .gitignore                       # file yang tidak ikut ke GitHub
├── CMakeLists.txt                   # konfigurasi build ROS 2
├── package.xml                      # metadata dan dependensi paket
│
├── config/
│   ├── asv_view.rviz                # tata letak RViz
│   └── bridge_parameters.yaml       # jembatan topik Gazebo <-> ROS 2
│
├── docs/
│   └── media/                       # gambar dan video untuk README
│       ├── camera_view.png          #   screenshot kamera robot + kotak deteksi
│       ├── foto_biru.png            #   hasil foto balok biru
│       ├── foto_hijau.png           #   hasil foto balok hijau
│       ├── gazebo_run.gif / .mp4    #   gerak robot di Gazebo
│       └── rviz_run.gif / .mp4      #   gerak robot di RViz
│
├── include/
│   └── asv_vision_navigation/       # (kosong, bawaan template paket)
│
├── launch/
│   └── gazebo.launch.py             # menjalankan Gazebo, bridge, dan robot
│
├── model/
│   ├── robot.xacro                  # model robot (kamera, roda, sensor)
│   ├── field.xacro                  # model lapangan
│   └── meshes/                      # bentuk 3D robot
│       ├── base.STL                 #   badan
│       ├── imu.STL                  #   IMU
│       ├── l_wheel.STL              #   roda kiri
│       └── r_wheel.STL              #   roda kanan
│
├── output/
│   └── nav_log.txt                  # log navigasi (dibuat saat run)
│
├── scripts/                         # SELURUH kode misi (Python)
│   ├── main.py                      # node ROS 2 utama
│   ├── mission.py                   # penghubung fase gerbang -> fase kubus
│   ├── config.py                    # semua parameter
│   ├── vision.py                    # deteksi warna dan geometri kamera
│   ├── planner.py                   # grid + A*
│   ├── utils.py                     # fungsi bantu (wrap, clip, Log)
│   │
│   ├── gate_nav.py                  # FASE 1: inti navigasi gerbang
│   ├── gate_map.py                  #   peta bola + penentuan gerbang
│   ├── gate_plan.py                 #   kurva Hermite / A*
│   ├── gate_safety.py               #   anti-tabrak, merayap, anti-macet
│   │
│   ├── cube_mission.py              # FASE 2: state machine foto, finish, parkir
│   ├── cube_percept.py              #   klasifikasi benda + ingatan
│   ├── cube_motion.py               #   gerak dasar, foto, orbit
│   ├── cube_finish.py               #   perkiraan finish + parkir
│   │
│   ├── debug_view.py                # jendela kamera debug
│   ├── ground_truth_tf.py           # visualisasi RViz (TIDAK dipakai misi)
│   │
│   └── output/                      # hasil run bila dijalankan dari scripts/
│       ├── foto_biru.png
│       ├── foto_hijau.png
│       ├── misi_log.txt
│       └── nav_log.txt
│
├── src/                             # (kosong, bawaan template paket)
│
└── world/
    └── field.sdf                    # dunia Gazebo (lapangan, gerbang, balok, bola)
```

> Folder kosong (`include/`, `src/`) tidak ikut ke GitHub karena git hanya menyimpan file. Folder `output/` dan `scripts/output/` berisi hasil run; file `.txt` di dalamnya diabaikan oleh `.gitignore`.

---

## 5. Penjelasan tiap file

### 5.1 Berkas ROS 2 dan simulasi

| File | Tugas |
|---|---|
| `CMakeLists.txt`, `package.xml` | Mendefinisikan paket ROS 2 `asv_vision_navigation`, dependensi, dan file yang dipasang saat `colcon build`. |
| `launch/gazebo.launch.py` | Satu perintah untuk membuka Gazebo dengan dunia `field.sdf`, memunculkan robot, dan menyalakan bridge topik. |
| `config/bridge_parameters.yaml` | Daftar topik yang dijembatani Gazebo ↔ ROS 2 (kamera, odometri, `cmd_vel`). |
| `config/asv_view.rviz` | Tata letak RViz siap pakai (robot, TF, jejak lintasan). |
| `world/field.sdf` | Lapangan 6 × 6 m berdinding, berisi gerbang merah-hijau, balok biru/hijau, dan bola finish. |
| `model/robot.xacro` | Deskripsi robot: roda diferensial, kamera depan (offset 0,11 m dan tinggi 0,088 m, miring 0,08 rad), IMU. |
| `model/field.xacro`, `model/meshes/*.STL` | Model lapangan dan bentuk 3D badan serta roda robot. |

### 5.2 Kode misi (`scripts/`)

#### Inti program

| File | Tugas |
|---|---|
| **`main.py`** | Node ROS 2 `asv_mission`. Berlangganan kamera dan odometri, mengubah odometri menjadi pose dunia, memanggil `Mission.update()` 30 kali per detik, lalu menerbitkan `/cmd_vel`. Menyimpan foto saat ada event `photo_blue` atau `photo_green`, dan mematikan node saat event `done`. |
| **`mission.py`** | Penghubung dua fase. Selama gerbang belum 10, memanggil `GateNavigator`. Setelah 10, memanggil `CubeMission`. Mengembalikan `(v, w, event)`. |
| **`config.py`** | Satu-satunya tempat parameter: nama topik, ukuran lapangan, parameter kamera, batas warna HSV, jarak foto, orbit, parkir, dan sakelar debug. Lihat [bagian 8](#8-konfigurasi-configpy). |
| **`utils.py`** | Fungsi bantu: `wrap` (sudut ke −π..π), `clip` (batasi nilai), dan kelas `Log` (tulis log, bisa dimatikan lewat `DEBUG_LOG`). |

#### Penglihatan dan perencanaan umum

| File | Tugas |
|---|---|
| **`vision.py`** | Deteksi warna HSV. `detect_blobs` mencari bola merah/hijau (blob gabungan dipecah jadi bulatan), `perceive` menyaring latar dan bentuk tidak bulat, `detect_shapes` mencari benda biru/hijau utuh, piringan finish, dan garis dinding. `pixel_to_world` mengubah piksel menjadi koordinat dunia memakai geometri kamera. |
| **`planner.py`** | Grid hunian (`Grid`), pencari jalur A* (`astar`), pemendek jalur (`shortcut`), dan pemadat titik jalur (`resample`). Rintangan hanya berasal dari kamera. |

#### Fase 1: navigasi gerbang

| File | Tugas |
|---|---|
| **`gate_nav.py`** | Kelas `GateNavigator` (inti). Berisi `step` (satu siklus kontrol), `_follow` (pure pursuit), `_check_passed` (deteksi gerbang sudah dilewati), `_update_gate` (ganti tujuan atau tidak), dan `_search_gate` (cari gerbang bila belum terlihat). |
| **`gate_map.py`** | Peta bola merah/hijau dari kamera dan penentuan gerbang. Menggabungkan deteksi antar frame, membuang bola hantu, memasangkan merah-hijau menjadi gerbang, dan menolak pasangan yang "melompati" gerbang lebih dekat (`_skips_buoy`). |
| **`gate_plan.py`** | Perencanaan jalur: kurva Hermite ke mulut gerbang, A* bila kurva gagal, lalu menuju titik tengah dan titik keluar. Mulut gerbang digeser mundur saat belokan tajam supaya robot lurus dulu. |
| **`gate_safety.py`** | Pengaman: menghindari bola yang terlalu dekat (`_safety`), berbelok sambil maju pelan agar roda tidak nyangkut (`_creep`), dan mundur sebentar bila diam 2 detik (`_anti_stuck`). |

#### Fase 2: foto, orbit, finish, parkir

| File | Tugas |
|---|---|
| **`cube_mission.py`** | Kelas `CubeMission`: state machine 12 state dan pengaman (`_protect`, `_limit_reversal`). Satu fungsi `_do_*` per state. |
| **`cube_percept.py`** | Persepsi: membedakan balok dan bola finish (`classify`), mengingat posisi balok biru/hijau, bola finish, dan piringan. |
| **`cube_motion.py`** | Gerak dasar: `_goto` (menuju titik), `_via` (titik antara bila terhalang), `_avoid` (hindari), `_search` (putar dan jelajah), `_approach_cube` (dekati dan foto), `_orbit` (mengitari balok biru dalam satu lengkung mulus). |
| **`cube_finish.py`** | Perkiraan lokasi finish (`_plan_finish`), pelacak arah finish yang terlihat, dan perencana parkir di 3 bola biru (`_plan_park`). |

#### Alat bantu (bukan bagian logika misi)

| File | Tugas |
|---|---|
| **`debug_view.py`** | Jendela "ASV kamera": frame kamera dengan kotak deteksi dan status misi. Mati otomatis bila tidak ada layar. Matikan manual: `SHOW_CAMERA = False`. |
| **`ground_truth_tf.py`** | Hanya untuk RViz. Membaca pose asli dari Gazebo lalu menerbitkan TF dan jejak lintasan. **Tidak dipakai oleh misi.** |

---

## 6. Alur state machine

### 6.1 Fase gerbang (`mission.py`)

```
search_gate ◄──► approach_gate      (diulang sampai 10 gerbang terlewati)
```

### 6.2 Fase kubus (`cube_mission.py`)

```
cari_biru ─► dekati_biru ─(foto biru)─► belakang_biru ─► dekati_hijau ─(foto hijau)─►
    ▲            │                          (orbit)            ▲
    └────────────┘ (hilang)                   └─► cari_hijau ──┘

─► ke_finish ─► cari_finish ─► menuju_parkir ─► lihat_ulang ─► parkir ─► luruskan ─► selesai
```

| State | Yang dilakukan robot |
|---|---|
| `cari_biru` | Berputar mencari balok biru. |
| `dekati_biru` | Mendekat sampai 0,55 m, diam sebentar, memotret. |
| `belakang_biru` | Mengitari balok biru dalam satu lengkung mulus ke sisi belakang. |
| `cari_hijau` | Mencari balok hijau bila belum terlihat. |
| `dekati_hijau` | Mendekat, diam sebentar, memotret. |
| `ke_finish` | Menuju perkiraan lokasi finish atau piringan finish yang terlihat. |
| `cari_finish` | Berputar dan menjelajah sampai 3 bola biru terlihat. |
| `menuju_parkir` | Menuju titik awal parkir (`pre`). |
| `lihat_ulang` | Mengukur ulang posisi bola dari dekat (mengatasi drift odometri). |
| `parkir` | Maju ke titik parkir di antara bola. |
| `luruskan` | Memutar di tempat agar arah robot lurus. |
| `selesai` | Berhenti, node dimatikan. |

---

## 7. Instalasi, build, dan menjalankan

### Prasyarat
- Ubuntu dengan ROS 2 (sesuaikan distro yang dipakai tim) dan Gazebo (`gz`)
- Paket ROS: `ros_gz_bridge`, `cv_bridge`
- Python 3: `numpy`, `opencv-python`

### Ambil kode dan build

```bash
cd ~/ros2_ws/src
git clone https://github.com/yasmi0/asv_vision_navigation.git
cd ~/ros2_ws
colcon build --packages-select asv_vision_navigation
source install/setup.bash
```

### Jalankan

Terminal 1, simulasi:
```bash
ros2 launch asv_vision_navigation gazebo.launch.py
```

Terminal 2, misi:
```bash
ros2 run asv_vision_navigation main.py
# atau langsung:
python3 ~/ros2_ws/src/asv_vision_navigation/scripts/main.py
```
> Sesuaikan perintah ini dengan cara `main.py` dipasang di `CMakeLists.txt`.

Terminal 3, opsional (tampilan RViz dari ground truth):
```bash
python3 ~/ros2_ws/src/asv_vision_navigation/scripts/ground_truth_tf.py
rviz2 -d ~/ros2_ws/src/asv_vision_navigation/config/asv_view.rviz
```

### Uji cepat misi foto saja
Di `config.py` ubah `START_PHASE = 'foto'` agar robot langsung ke tahap balok.

---

## 8. Konfigurasi (`config.py`)

| Parameter | Nilai bawaan | Fungsi |
|---|---|---|
| `TOPIC_POSE`, `TOPIC_CMD_VEL`, `TOPIC_CAMERA` | `/asv_robot/odom`, `/cmd_vel`, `/camera/image_raw` | Nama topik ROS. |
| `START_POSE` | `(2.4, -2.1, π/2)` | Titik spawn, untuk mengubah odometri menjadi koordinat dunia. |
| `CAMERA_*` | dari `robot.xacro` | Parameter kamera. **Kalibrasi ulang bila model kamera berubah.** |
| `COLOR_RANGES` | rentang HSV | Batas warna merah, hijau, biru, piringan. **Tuning sesuai pencahayaan Gazebo.** |
| `START_PHASE` | `'gerbang'` | `'gerbang'` = misi penuh, `'foto'` = langsung tahap foto. |
| `NUM_GATES` | `10` | Jumlah gerbang. |
| `GATE_PASS_ALONG` | `0.05` | Jarak lewat bidang gerbang agar dianggap lolos. Aman 0,05–0,12. **Harus < 0,15.** |
| `PHOTO_DISTANCE` | `0.55` | Jarak foto ke balok (m). |
| `FINISH_HINT_ANGLE`, `FINISH_HINT_DIST` | `44°`, `3.0 m` | Perkiraan lokasi finish relatif ke balok. `FINISH_HINT_DIST = 0` = murni kamera. |
| `BLUE_BYPASS` | `'auto'` | Sisi balok biru yang dilewati: `auto`, `kanan`, `kiri`. |
| `ORBIT_R` | `0.50` | Radius orbit balok biru (m). |
| `ORBIT_SPEED` | `0.13` | Kecepatan orbit (m/s). |
| `ORBIT_GAIN` | `0.7` | Gain belok orbit. |
| `ORBIT_LOOKAHEAD` | `0.7` | Jarak titik target di depan robot pada lingkaran orbit (rad). |
| `PARK_GAP` | `0.28` | Jarak parkir dari bola tengah (m). |
| `SHOW_CAMERA` | `True` | Jendela kamera debug. |
| `DEBUG_LOG` | `True` | Tulis `nav_log.txt` dan `misi_log.txt`. |

---

## 9. Keluaran program

Disimpan di folder `output/` (atau `scripts/output/`):

| File | Isi |
|---|---|
| `foto_biru.png` | Foto balok biru saat event `photo_blue`. |
| `foto_hijau.png` | Foto balok hijau saat event `photo_green`. |
| `nav_log.txt` | Log fase gerbang (pose, peta bola, kandidat gerbang, keputusan). |
| `misi_log.txt` | Log fase kubus (state, posisi balok, bola). |

> Bila ada masalah di Gazebo, baca `nav_log.txt` dan `misi_log.txt`.

---

## 10. Pemecahan masalah

| Gejala | Penyebab dan solusi |
|---|---|
| `AttributeError: GATE_PASS_ALONG` | `config.py` tidak punya konstanta itu. Tambahkan `GATE_PASS_ALONG = 0.05`. |
| Robot tak pernah menghitung gerbang lewat | `GATE_PASS_ALONG` terlalu besar. Harus < 0,15. |
| Program berhenti sendiri saat tanpa layar | Set `SHOW_CAMERA = False`. Tanpa `DISPLAY`, jendela dimatikan otomatis. |
| Balok tidak terdeteksi / salah warna | Tuning `COLOR_RANGES` sesuai pencahayaan. |
| Jarak objek meleset | Kalibrasi ulang `CAMERA_*` sesuai `robot.xacro`. |
| Robot menyenggol bola gerbang | Baca `nav_log.txt` saat kejadian untuk analisis. |
