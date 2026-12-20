# ASV Vision Navigation — KKI 2026

Paket ROS 2 untuk misi autonomous surface vehicle (ASV) pada Kontes Kapal Indonesia (KKI) 2026, dijalankan di simulasi Gazebo. Robot bernavigasi **hanya dari kamera dan odometri** (tanpa ground truth, tanpa koordinat waypoint tetap).

## Misi

1. **Gerbang**: melewati 10 gerbang bola merah-hijau. Tujuan tiap gerbang adalah titik tengah merah-hijau yang dihitung dari kamera.
2. **Foto balok biru**, lalu mengitari balok biru melewati sisi belakangnya.
3. **Foto balok hijau**.
4. **Finish**: mencari 3 bola biru dan **parkir** di antaranya.

## Struktur repositori

```
asv_vision_navigation/
├── CMakeLists.txt, package.xml
├── launch/gazebo.launch.py        # menjalankan Gazebo + bridge + robot
├── world/field.sdf                # lapangan
├── model/                         # robot.xacro, field.xacro, meshes
├── config/                        # asv_view.rviz, bridge_parameters.yaml
└── scripts/                       # seluruh kode misi (Python)
    ├── main.py                    # node ROS2: odometri + kamera -> /cmd_vel
    ├── mission.py                 # state machine: gerbang -> foto -> finish
    ├── config.py                  # semua parameter (kamera, warna HSV, misi)
    ├── vision.py                  # deteksi warna -> blob/bentuk -> koordinat dunia
    ├── planner.py                 # grid + A*
    ├── gate_nav.py                # inti navigasi gerbang
    ├── gate_map.py                #   peta balok + penentuan gerbang
    ├── gate_plan.py               #   kurva Hermite / A* ke mulut gerbang
    ├── gate_safety.py             #   anti-tabrak, merayap, anti-macet
    ├── cube_mission.py            # state machine misi kubus + pengaman
    ├── cube_percept.py            #   klasifikasi benda + ingatan
    ├── cube_motion.py             #   gerak dasar, foto, orbit balok biru
    ├── cube_finish.py             #   perkiraan finish + parkir
    ├── debug_view.py              # jendela kamera + kotak deteksi (debug)
    ├── ground_truth_tf.py         # hanya visualisasi RViz (TIDAK dipakai misi)
    └── utils.py
```

## Prasyarat

- Ubuntu + ROS 2 (sesuaikan distro yang dipakai tim) dan Gazebo (`gz`)
- `ros_gz_bridge`, `cv_bridge`
- Python 3: `numpy`, `opencv-python` (atau `python3-opencv`)

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select asv_vision_navigation
source install/setup.bash
```

## Menjalankan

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

> Sesuaikan perintah di atas dengan cara `main.py` dipasang di `CMakeLists.txt`.

Topik yang dipakai (ubah di `config.py`): `/asv_robot/odom`, `/cmd_vel`, `/camera/image_raw`.

## Konfigurasi penting (`scripts/config.py`)

| Parameter | Fungsi |
|---|---|
| `START_PHASE` | `'gerbang'` = misi penuh, `'foto'` = langsung misi foto (uji cepat) |
| `NUM_GATES` | jumlah gerbang |
| `COLOR_RANGES` | batas HSV tiap warna (tuning sesuai pencahayaan Gazebo) |
| `FINISH_HINT_ANGLE`, `FINISH_HINT_DIST` | perkiraan lokasi finish relatif ke balok; `FINISH_HINT_DIST = 0` = murni kamera |
| `BLUE_BYPASS` | sisi balok biru yang dilewati: `auto` / `kanan` / `kiri` |
| `ORBIT_R`, `ORBIT_SPEED`, `ORBIT_GAIN`, `ORBIT_LOOKAHEAD` | orbit di belakang balok biru |
| `GATE_PASS_ALONG` | jarak lewat bidang gerbang agar dianggap lolos (harus < 0.15) |
| `SHOW_CAMERA` | jendela kamera debug (otomatis mati bila tanpa layar) |
| `DEBUG_LOG` | tulis `nav_log.txt` dan `misi_log.txt` |

## Keluaran

Disimpan di folder `output/` (di `scripts/output/` bila ada):

- `foto_biru.png`, `foto_hijau.png`: foto misi
- `nav_log.txt`, `misi_log.txt`: log debug (kirim file ini saat melaporkan masalah)

## Status

- Logika diuji pada simulasi sederhana (loop tertutup); **pengujian penuh di Gazebo masih berjalan**.
- Parameter kamera (`CAMERA_*`) dan HSV perlu dicek ulang bila model/pencahayaan berubah.

## Tim

| Nama | Peran |
|---|---|
| _isi nama_ | _isi peran_ |

## Alur kerja Git tim

- Cabang utama: `main` (selalu bisa dijalankan).
- Fitur/perbaikan di cabang sendiri, contoh `fitur/orbit-biru`, `fix/gerbang-4`.
- Pesan commit singkat dan jelas, contoh: `gate_plan: geser mulut gerbang saat belok tajam`.
- Sebelum push: `git pull --rebase origin main`.
- Jangan commit `build/`, `install/`, `log/`, dan log besar (lihat `.gitignore`).