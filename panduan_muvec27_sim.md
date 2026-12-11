# Panduan Menjalankan & Memahami Simulasi ROV MUVEC27 (`muvec27_sim`)

Dokumen ini adalah panduan lengkap untuk menjalankan, mengoperasikan, dan memodifikasi paket simulasi **`muvec27_sim`** (Stonefish v1.6 + ROS 2 Lyrical) berdasarkan skenario misi di [MUVEC27_Misi_dan_Penyelesaian.md](file:///home/kizzu/ros2_ws/MUVEC27_Misi_dan_Penyelesaian.md) dan baseline [muvec27_sim.py](file:///home/kizzu/ros2_ws/muvec27_sim.py).

---

## 1. Struktur File Paket `muvec27_sim`

Lokasi package: [`/home/kizzu/ros2_ws/src/muvec27_sim/`](file:///home/kizzu/ros2_ws/src/muvec27_sim)

| File / Folder | Fungsi |
|---|---|
| [muvec27_rov.scn](file:///home/kizzu/ros2_ws/src/muvec27_sim/scenarios/muvec27_rov.scn) | Model ROV `MUVEC27` (`~9.07 kg`, 6 thruster, gripper 3-axis, 2 kamera, 2 lampu, IMU, pressure, odom) |
| [muvec27_round1.scn](file:///home/kizzu/ros2_ws/src/muvec27_sim/scenarios/muvec27_round1.scn) | Arena Kolam UTM Round 1 (kedalaman `1.8 m`, Start, END, G1, G2, 5 pelampung, Flare) |
| [muvec27_final.scn](file:///home/kizzu/ros2_ws/src/muvec27_sim/scenarios/muvec27_final.scn) | Arena Kolam UTM Final Round (Start, tiang nomor seri, 3 objek, bola putih, bucket merah, pelat QR) |
| [rov_controller.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_controller.py) | Node kendali: baca `/joy` (atau `/cmd_vel`), PID *heading hold* & *depth hold*, alokasi 6 thruster + 3 servo gripper + toggle lampu |
| [rov_hud.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_hud.py) | Jendela operator OpenCV: kamera depan & bawah berdampingan, reticle, telemetri, peringatan dasar kolam & flare, deteksi QR, tombol `S` untuk snapshot |
| [muvec27.launch.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/launch/muvec27.launch.py) | Launch file inti yang menjalankan `stonefish_simulator`, `joy_node`, `rov_controller.py`, dan `rov_hud.py` |
| [round1.launch.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/launch/round1.launch.py) / [final.launch.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/launch/final.launch.py) | Shortcut launch untuk masing-masing ronde |
| `data/` | Mesh `propeller.obj` dan tekstur arena (`start_box.png`, `end_box.png`, `serial_plate.png`, `qr_plate.png`, `objects_board.png`, `pool_tile.png`, `propeller_tex.png`) |

---

## 2. Cara Menjalankan Simulasi

Setiap kali membuka terminal baru, source workspace dulu:

```bash
source /home/kizzu/ros2_ws/install/setup.bash
```

### A. Menjalankan Misi Round 1

```bash
ros2 launch muvec27_sim round1.launch.py
```

### B. Menjalankan Misi Final Round

```bash
ros2 launch muvec27_sim final.launch.py
```

### C. Opsi Argumen Launch

Kamu bisa mengatur ukuran jendela Stonefish, kualitas grafis, dan HUD langsung dari command line:

```bash
ros2 launch muvec27_sim round1.launch.py \
  window_res_x:=1600 \
  window_res_y:=900 \
  rendering_quality:=medium \
  use_hud:=true
```

- `window_res_x` / `window_res_y`: ukuran jendela Stonefish (default `1280×720`; bisa diturunkan mis. `960×540` jika ingin FPS kamera lebih tinggi).
- `rendering_quality`: `low` (default), `medium`, atau `high`.
- `use_hud`: `true` (default) untuk membuka jendela OpenCV dual-kamera + telemetri; `false` untuk menonaktifkannya.

---

## 3. Kontrol Gamepad (`/joy`) & Keyboard Fallback

> **Tidak perlu menjalankan file terpisah:** saat menjalankan `round1.launch.py` atau `final.launch.py`, launch file [muvec27.launch.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/launch/muvec27.launch.py) sudah otomatis menyalakan `joy_node` (pembaca gamepad ke `/joy`) dan [rov_controller.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_controller.py) sekaligus.

### A. Cek Gamepad Terdeteksi di Linux

Sebelum launch, pastikan gamepad sudah terbaca oleh sistem:

```bash
ls -l /dev/input/js*
```

Jika belum ada `/dev/input/js0`, cek koneksi USB/Bluetooth gamepad. Untuk mengecek gamepad saja tanpa membuka simulasi (atau melihat nomor axis/tombol mentah):

```bash
source /home/kizzu/ros2_ws/install/setup.bash
ros2 run joy joy_node
# Di terminal lain:
ros2 topic echo /joy
```

### B. Peta Kontrol Gamepad (Standard Linux XInput)

Mapping berikut diimplementasikan di `_on_joy()` pada [rov_controller.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_controller.py#L187-L227):

#### 1) Gerak ROV (Thruster)
| Input Gamepad | Indeks `/joy` | Gerakan ROV |
|---|---|---|
| **Left Stick Atas / Bawah** | `axes[1]` | **Maju / Mundur** (*Surge*) |
| **Left Stick Kiri / Kanan** | `axes[0]` | **Geser Kiri / Kanan** (*Sway*) |
| **Right Stick Kiri / Kanan** | `axes[3]` (atau `axes[2]` di stik 4-axis) | **Putar Kiri / Kanan** (*Yaw*) |
| **Right Stick Atas / Bawah** | `axes[4]` (atau `axes[3]` di stik 4-axis) | **Naik / Turun** (*Heave* — saat *Depth Hold* ON, menggeser target kedalaman) |

#### 2) Gripper 3-Axis
| Input Gamepad | Indeks `/joy` | Fungsi Gripper |
|---|---|---|
| **D-Pad Kiri / Kanan** | `axes[6]` | **Axis 1 (`arm_yaw`)**: putar lengan kiri/kanan (`-0.70 .. +0.70 rad`) |
| **D-Pad Atas / Bawah** | `axes[7]` | **Axis 2 (`arm_pitch`)**: angkat/turunkan lengan (`-0.40 .. +1.15 rad`) |
| **LB / RB** | `buttons[4]` / `buttons[5]` | **Axis 3 (`gripper_jaw`)**: `LB` buka capit (`-0.85`), `RB` tutup capit (`+0.30`) |
| **Back / Select** | `buttons[6]` | Reset 3-axis gripper ke posisi awal (`yaw=0.0, pitch=0.15, jaw=-0.60`) |

#### 3) Fitur Bantu Pilot & Lampu
| Input Gamepad | Indeks `/joy` | Fungsi |
|---|---|---|
| **Tombol A (Cross)** | `buttons[0]` | Toggle **Depth Hold** ON/OFF (default: **ON**) |
| **Tombol B (Circle)** | `buttons[1]` | Toggle **Heading Hold** ON/OFF (default: **ON**) |
| **Tombol X (Square)** | `buttons[2]` | **Makro Putar 180°** (balik arah di tempat untuk Round 1) |
| **Tombol Y (Triangle)** | `buttons[3]` | **Naik Cepat** (target kedalaman naik `0.45 m`, minimal `0.35 m`, untuk hindari penalti dasar kolam) |
| **Tombol Start** | `buttons[7]` | Toggle **Lampu Depan & Bawah** ON/OFF |

> **Catatan jika arah stik/tombol terbalik atau tertukar:** Beberapa merek gamepad memakai nomor axis berbeda (terutama D-Pad atau stik kanan). Cek output `ros2 topic echo /joy` lalu sesuaikan indeks axis/button di `_on_joy()` pada [rov_controller.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_controller.py), lalu rebuild dengan `colcon build --packages-select muvec27_sim`.

### C. Kendali Tanpa Gamepad (Keyboard Fallback via `/cmd_vel`)

Jika belum ada gamepad terpasang, [rov_controller.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_controller.py) otomatis menerima pesan `geometry_msgs/msg/Twist` dari `/cmd_vel` (selama gamepad tidak disentuh dalam `0.5 s` terakhir):

```bash
source /home/kizzu/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## 4. Menggunakan Jendela HUD Operator (`rov_hud.py`)

Jendela **`MUVEC27 Operator HUD`** menampilkan:
1. **Kamera Depan (kiri)** & **Kamera Bawah (kanan)** dengan *crosshair reticle* hijau di tengah layar untuk membidik gerbang, flare, nomor seri, bola, bucket, dan QR code.
2. **Baris Telemetri:** Kedalaman aktual vs target (`Depth Hold`), Heading aktual vs target (`Heading Hold`), status lampu, sudut 3 axis gripper, dan posisi dunia `(X, Y, Z)` NED.
3. **Detektor Misi Otomatis:**
   - `FLOOR CONTACT!` (merah): muncul bila bagian bawah ROV menyentuh kedalaman lantai `>= 1.79 m`.
   - `FLARE TOUCHED (+10)!` (hijau): muncul di Round 1 saat ROV menyentuh area `Flare` (`X=3.5, Y=16.3`).
   - `QR: MUVEC27-FINAL-QR-VERIFIED-2027` (hijau muda): muncul otomatis begitu `cv2.QRCodeDetector` berhasil membaca pelat QR dari kamera bawah/depan.
4. **Ambil Foto Misi:** Tekan tombol **`S`** saat jendela HUD aktif untuk menyimpan gambar resolusi asli kamera depan & bawah ke folder `~/ros2_ws/snapshots/`.

---

## 5. Daftar Topik & Service ROS 2 Penting

| Topik / Service | Tipe | Arah / Keterangan |
|---|---|---|
| `/rov/front_cam/image_color` | `sensor_msgs/msg/Image` | Feed kamera depan (`640×360`, target 20 Hz) |
| `/rov/bottom_cam/image_color` | `sensor_msgs/msg/Image` | Feed kamera bawah (`640×360`, target 20 Hz) |
| `/rov/imu` | `sensor_msgs/msg/Imu` | Orientasi & kecepatan sudut untuk *heading hold* |
| `/rov/pressure` | `sensor_msgs/msg/FluidPressure` | Tekanan hidrostatik (*gauge*, `depth = P / (997 * 9.80665)`) |
| `/rov/odom` | `nav_msgs/msg/Odometry` | Posisi ground-truth ROV di dunia NED |
| `/rov/thruster_setpoints` | `std_msgs/msg/Float64MultiArray` | Perintah gaya 6 thruster dalam Newton (`-20 .. +20 N`) |
| `/rov/servo_setpoints` | `sensor_msgs/msg/JointState` | Target sudut 3 axis gripper (`MUVEC27/arm_yaw`, `arm_pitch`, `gripper_jaw`) |
| `/rov/joint_states` | `sensor_msgs/msg/JointState` | Posisi, kecepatan, dan torsi aktual 3 joint gripper |
| `/rov/front_light/set_enabled` | `std_srvs/srv/SetBool` | Nyalakan/matikan lampu depan |
| `/rov/bottom_light/set_enabled` | `std_srvs/srv/SetBool` | Nyalakan/matikan lampu bawah |

---

## 6. Cara Mengubah / Menyesuaikan Simulasi Setelah Ini

1. **Rebuild setelah mengedit kode/skenario/launch:**
   ```bash
   cd /home/kizzu/ros2_ws
   source /opt/ros/lyrical/setup.bash
   colcon build --packages-select muvec27_sim
   ```
   *(Catatan: `muvec27_sim` memakai `ament_cmake`, jadi file `.py`, `.scn`, dan `.launch.py` disalin ke `install/muvec27_sim/`. Selalu jalankan `colcon build --packages-select muvec27_sim` setiap selesai mengedit file di `src/muvec27_sim/`.)*
2. **Mengganti model ROV placeholder dengan desain CAD final:** Ikuti langkah-langkah di [panduan_simulasi_stonefish_rov.md](file:///home/kizzu/ros2_ws/panduan_simulasi_stonefish_rov.md) dan edit [muvec27_rov.scn](file:///home/kizzu/ros2_ws/src/muvec27_sim/scenarios/muvec27_rov.scn).
3. **Catatan bug upstream Stonefish v1.6 yang sudah ditangani:**
   - Urutan `<actuator type="servo">` diletakkan **sebelum** `<actuator type="simple_thruster">` di `muvec27_rov.scn` agar publisher `/rov/joint_states` dan subscriber `/rov/servo_setpoints` di `stonefish_ros2` tetap terinisialisasi.
   - `SimpleThruster` menerima input gaya dalam **Newton** (`-20..20`), bukan nilai ternormalisasi `-1..1`.
   - Tag `<contact>` tidak dipakai di `.scn` karena bug *use-after-move* pada `SimulationManager::AddContact` di Stonefish v1.6; deteksi kontak dasar & flare digantikan oleh pengecekan posisi `/rov/odom` di `rov_hud.py`.

---

## 7. Troubleshooting & Tuning Performa (Gripper Jiggling & FPS Kamera)

Bagian ini mencatat akar masalah dan solusi yang sudah diterapkan ketika muncul getaran pada gripper dan stream kamera yang patah-patah:

### A. Gripper Bergetar (*Jiggling*)
- **Akar masalah:** Di Stonefish ([Servo.cpp](file:///home/kizzu/stonefish/Library/src/actuators/Servo.cpp#L249) dan [FeatherstoneEntity.cpp](file:///home/kizzu/stonefish/Library/src/entities/FeatherstoneEntity.cpp#L585)), `position_gain` (`kp`) bukan gain torsi dalam `N·m/rad`, melainkan faktor kekakuan/ERP Bullet `btMultiBodyJointMotor` berskala **`0.0 .. 1.0`**. Nilai terlalu besar (`6.0–10.0`) bersama torsi maksimum tinggi (`15–25 N·m`) pada link gripper ringan (`0.065–0.086 kg`) membuat motor berosilasi tiap langkah fisika (`100 Hz`).
- **Solusi yang diterapkan:**
  1. Di [muvec27_rov.scn](file:///home/kizzu/ros2_ws/src/muvec27_sim/scenarios/muvec27_rov.scn#L139-L157): set `position_gain="0.4"`, `velocity_gain="0.5"`, dan `max_torque="3.5–5.0"`.
  2. Di [muvec27.launch.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/launch/muvec27.launch.py#L31): naikkan `simulation_rate` dari `100.0` menjadi `240.0` Hz agar motor Featherstone lebih halus (fisika tetap berjalan 100% real-time, terukur `/rov/odom` `30.0 Hz`).
- **Hasil terukur:** Kecepatan osilasi joint di `/rov/joint_states` turun dari `~1.32 rad/s` menjadi `~0.00001 rad/s` dan effort turun dari `-25.0` menjadi `0.004–0.057`.
- **Aturan jika menambah servo baru nanti:** selalu jaga `position_gain` di rentang `0.2 .. 0.8` (≤ `1.0`) dan sesuaikan `max_torque` dengan berat link.

### B. Kamera Stream Ngeframe / Lag
- **Akar masalah:**
  1. Stonefish merender **3 view OpenGL sekaligus** per siklus render (jendela utama + `front_cam` + `bottom_cam`) dengan shader air/cahaya.
  2. [rov_hud.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_hud.py) sebelumnya menjalankan `cv2.QRCodeDetector().detectAndDecode()` pada kedua kamera setiap `50 ms` (`40×/detik`) di thread UI dengan antrean subscriber `depth=5`.
- **Solusi yang diterapkan:**
  1. Resolusi `front_cam` & `bottom_cam` di [muvec27_rov.scn](file:///home/kizzu/ros2_ws/src/muvec27_sim/scenarios/muvec27_rov.scn#L252-L266) diset ke `640×360` (sama persis dengan ukuran panel HUD sehingga tidak perlu resize CPU dan beban piksel GPU turun >2×).
  2. Default `rendering_quality` di [muvec27.launch.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/launch/muvec27.launch.py#L23) diset ke `low`.
  3. Di [rov_hud.py](file:///home/kizzu/ros2_ws/src/muvec27_sim/scripts/rov_hud.py#L32-L102): subscriber memakai `qos_profile_sensor_data` (membuang frame lama agar tidak menumpuk) dan deteksi QR di-throttle ke **2 Hz** (setiap `0.5 s`).
- **Jika masih ingin FPS lebih tinggi:** kecilkan ukuran jendela utama saat launch (`window_res_x:=960 window_res_y:=540`), atau matikan salah satu kamera di `muvec27_rov.scn` saat tidak dibutuhkan.
