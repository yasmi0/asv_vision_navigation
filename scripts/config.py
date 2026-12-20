#!/usr/bin/env python3
import math

# ---------- Topik ROS ----------
TOPIC_POSE = "/asv_robot/odom"
TOPIC_CMD_VEL = "/cmd_vel"
TOPIC_CAMERA = "/camera/image_raw"

# ---------- Dunia & robot ----------
FIELD_W = 6.0
FIELD_H = 6.0
WALL_INNER = 2.95
START_POSE = (2.4, -2.1, math.pi / 2)    
ROBOT_SAFE_R = 0.15
TRACK = 0.20             # jarak antar roda kiri-kanan (m)  

# ---------- Ukuran objek nyata (untuk triangulasi dari kamera) ----------
BUOY_RADIUS = 0.048      # diameter ~0.097 m (rasio D/tinggi-kamera=1.1 terukur x tinggi 0.088 dari xacro)
FINISH_BUOY_RADIUS = 0.03
BLUE_CUBE_SIZE = (0.4, 0.2, 0.1)     # w, h, tinggi
GREEN_CUBE_SIZE = (0.3, 0.16, 0.1)

# ---------- Kamera ----------
# !!! HARUS DIKALIBRASI ULANG sesuai model di Gazebo !!!
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FX = 399.8        # dari xacro: horizontal_fov 1.35 rad, lebar 640 px
CAMERA_FY = 399.8
CAMERA_CX = 320.0
CAMERA_CY = 240.0
CAMERA_OFFSET_X = 0.11   # xacro: front_camera_joint xyz="0.11 0 0.088"
CAMERA_OFFSET_Y = 0.00
CAMERA_OFFSET_Z = 0.088
CAMERA_PITCH_RAD = 0.08  # xacro: rpy="0 0.08 0" 
HORIZON_ROW = CAMERA_CY - CAMERA_FY * math.tan(CAMERA_PITCH_RAD)   # = 207.95; terukur 207.5
CAMERA_TILT_DEG = math.degrees(math.atan((CAMERA_CY - HORIZON_ROW) / CAMERA_FY))

# ---------- Warna HSV ----------
# !!! TUNING sesuai pencahayaan Gazebo !!!
COLOR_RANGES = {
    # Balok di Gazebo jenuh penuh (S=255). Lantai (S~92) dan dinding (S~98) juga berhue hijau,
    # jadi batas saturasi dinaikkan ke 170 agar keduanya tidak terbaca sebagai balok.
    'red':   ((  0, 170,  60), ( 10, 255, 255)),
    'red2':  ((170, 170,  60), (180, 255, 255)),
    'green': (( 40, 170,  60), ( 85, 255, 255)),
    'blue':  ((108, 150,  30), (130, 255, 255)),  # bola finish biru gelap (V~100); piringan (H~98) jangan ikut
    'disc':  (( 85, 120,  50), (104, 255, 255)),  # piringan finish biru muda
}
MIN_BLOB_AREA = 15

# ---------- Navigasi gerbang (gate_nav.py) ----------
GATE_PASS_ALONG = 0.05     # m: gerbang dianggap dilewati bila pusat robot melewati bidang gerbang sejauh ini (aman 0.05-0.12; JANGAN >= 0.15, robot tak pernah dianggap lewat)
NUM_GATES = 10             # jumlah gerbang yang harus dilalui
GATE_WIDTH_NOMINAL = 0.43  
MAX_RANGE = 2.0            # m; dengan kamera 0.088 m, 1 px galat = ~6% jarak pada 2 m
OBSTACLE_R = 0.10          # radius balok 0.048 + setengah lebar robot 0.111 (m)
BG_AREA_FRAC = 0.12        # blob lebih besar dari 12% gambar = latar, bukan balok
BG_WIDTH_FRAC = 0.50       # blob lebih lebar dari 50% gambar = latar
RES = 0.05                 # resolusi grid planner (m)

# ---------- Debug ----------
SHOW_CAMERA = True          # jendela tampilan kamera + deteksi (butuh layar; False = matikan)
DEBUG_LOG = True           # tulis nav_log.txt & misi_log.txt (False = matikan)

# ---------- Kontrol ----------
W_MAX = 1.2
PIVOT_CREEP = 0.04         # m/s maju pelan saat harus berputar di tempat (0 = matikan, pivot murni)

# ---------- Misi foto & parkir (cube_mission.py) ----------
START_PHASE = 'gerbang'    # 'gerbang' = misi penuh | 'foto' = langsung misi foto (untuk uji cepat)
PHOTO_DISTANCE = 0.55      # jarak foto ke kubus
PHOTO_TOL_DIST = 0.08      # m: toleransi jarak foto
PHOTO_TOL_BEARING = 0.10   # rad: toleransi arah 
PHOTO_HOLD_TICKS = 20      # tick @30Hz diam sebelum foto
CUBE_MIN_WIDTH = 0.13      # m: benda lebih lebar dari ini = balok, bukan bola
CUBE_MAX_RANGE = 3.5
GREEN_NEAR_BLUE = 2.2      # m: balok hijau yang dekat balok biru dianggap pasangan balok biru (untuk petunjuk arah finish)
FINISH_MAX_RANGE = 2.5     # m: bola sejauh ini masuk peta; lebih jauh hanya dipakai sebagai arah
# Petunjuk lokasi finish RELATIF terhadap dua balok 
FINISH_HINT_ANGLE = 44.0   # derajat, + = ke kiri dari garis balok biru -> balok hijau
FINISH_HINT_DIST = 3.0     # m dari balok hijau (0 = tanpa petunjuk, hanya cari dengan kamera)
BLUE_BYPASS = 'auto'       # ujung balok biru yang dilewati: 'auto' (jauhi hijau) | 'kanan' | 'kiri'
ORBIT_LOOKAHEAD = 0.7     # rad: target pure-pursuit di depan robot sepanjang lingkaran orbit (lebih besar = lebih mulus)
ORBIT_SPEED = 0.13         # m/s kecepatan mengitari balok biru
ORBIT_GAIN = 0.7           # gain belok (rad/s per rad galat arah); 0.7 ~ v/ORBIT_R sehingga lengkung stabil
ORBIT_R = 0.50             # m: radius memutari balok biru  
PARK_GAP = 0.28            # m dari bola tengah saat parkir (bila 3 bola segaris)