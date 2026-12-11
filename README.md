# Simulasi ROV MUVEC27 (Stonefish + ROS 2)

Workspace ROS 2 untuk mensimulasikan kendaraan bawah air (ROV) beserta arena misi kompetisi **MUVEC27 (IMarEST UTM)** menggunakan simulator **Stonefish v1.6** di **ROS 2 Lyrical (Ubuntu 26.04)**, lengkap dengan kendali **gamepad**, **PID *depth hold* & *heading hold***, **gripper 3-axis**, **kamera depan & bawah**, **lampu penerangan**, serta **HUD operator berbasis OpenCV**.

---

## 1. Penjelasan Program

Repository ini berisi dua jenis simulasi yang saling melengkapi:

### A. Simulasi Fisika & Visual 3D Full-Mission (`src/muvec27_sim` + `src/stonefish_ros2`)
Menggunakan **Bullet Physics 3.26** dan **OpenGL 4.x** melalui bridge `stonefish_ros2` untuk menjalankan simulasi ROV 6-DOF secara real-time:
- **Model ROV (`MUVEC27`):** Bobot total `~9.07 kg` dengan *net buoyancy* sedikit positif (`~+1.95 N`), 6 thruster (4 horizontal *vectored* `45°` + 2 vertikal), sensor IMU (`50 Hz`), sensor tekanan/kedalaman (`25 Hz`), odometry (`30 Hz`), kamera depan & bawah (`640×360`, `20 Hz`), serta lampu spotlight depan & bawah yang dapat dinyalakan/dimatikan lewat service ROS 2.
- **Gripper 3-Axis:** Manipulator depan-bawah dengan 3 joint servo (`arm_yaw`, `arm_pitch`, `gripper_jaw`) untuk mengambil bola dan menjatuhkannya ke dalam bucket.
- **Arena Misi Lengkap:**
  - **Round 1 (`muvec27_round1.scn`):** Kolam kedalaman `1.8 m`, kotak `Start` & `END`, `Gerbang 1`, `Gerbang 2`, 5 pelampung oranye, dan `Flare`.
  - **Final Round (`muvec27_final.scn`):** Kotak `Start`, tiang nomor seri (`MUVEC-27-A49`), papan 3 objek (segitiga hijau, lingkaran merah, bintang kuning), bola putih dinamis, bucket merah berongga, dan pelat QR code di dasar kolam.
- **Sistem Kendali (`rov_controller.py`):** Membaca input gamepad (`/joy`) atau fallback `/cmd_vel`, menjalankan PID *heading hold* + *depth hold*, mengalokasikan gaya ke 6 thruster dengan prioritas yaw, menggerakkan gripper 3-axis, serta mengontrol lampu depan/bawah.
- **HUD Operator (`rov_hud.py`):** Menampilkan kamera depan & bawah berdampingan lengkap dengan reticle, telemetri kedalaman/heading/gripper/posisi NED, deteksi kontak dasar kolam & flare, pembacaan QR code otomatis (`cv2.QRCodeDetector`), dan fitur ambil snapshot (`S`).

### B. Baseline Simulasi Matematis 4-DOF (`muvec27_sim.py`)
Skrip Python mandiri (tanpa ROS 2 dan tanpa rendering 3D) berbasis model dinamika 4-DOF (*surge, sway, heave, yaw*) untuk menguji karakterisasi PID, estimasi lintasan Round 1 & Final Round, sensitivitas kecepatan jelajah, serta perhitungan kualitas optik bawah air.

---

## 2. Struktur Workspace

```text
ros2_ws/
├── README.md                          # Dokumentasi utama (file ini)
├── MUVEC27_Misi_dan_Penyelesaian.md   # Analisis misi & aturan kompetisi MUVEC27
├── muvec27_sim.py                     # Baseline simulasi matematis 4-DOF (Python)
├── panduan_muvec27_sim.md             # Panduan detail operasi, gamepad, topik, & tuning
├── panduan_simulasi_stonefish_rov.md  # Panduan integrasi desain CAD ROV ke Stonefish
├── rangkuman_percakapan.md            # Catatan build Stonefish/ROS 2 & konsep fundamental
├── snapshots/                         # Hasil foto kamera dari tombol [S] pada HUD
└── src/
    ├── stonefish_ros2/                # Paket bridge Stonefish v1.6 untuk ROS 2 Lyrical
    └── muvec27_sim/                   # Paket simulasi ROV & arena MUVEC27
        ├── data/                      # Mesh propeller (.obj) & tekstur arena (.png)
        ├── scenarios/                 # Deskripsi ROV & arena Round 1 / Final (.scn)
        ├── scripts/                   # Node Python: rov_controller.py & rov_hud.py
        └── launch/                    # muvec27.launch.py, round1.launch.py, final.launch.py
```

---

## 3. Prasyarat & Build

1. **Lingkungan sistem:**
   - **OS & ROS 2:** Ubuntu 26.04 dengan ROS 2 Lyrical (`/opt/ros/lyrical`).
   - **Library Stonefish v1.6:** sudah ter-install di sistem (`/usr/local/lib/libStonefish.so`) beserta dukungan OpenGL `>= 4.3`.
   - **Paket ROS 2 & Python:** `joy`, `cv_bridge`, `image_transport`, `opencv-python` (`cv2`), `numpy`, `Pillow`, `matplotlib` (untuk `muvec27_sim.py`).

2. **Build workspace:**
   ```bash
   cd /home/kizzu/ros2_ws
   source /opt/ros/lyrical/setup.bash
   colcon build --packages-select stonefish_ros2 muvec27_sim
   ```
   > Jika hanya mengubah file di dalam `src/muvec27_sim/`, cukup jalankan `colcon build --packages-select muvec27_sim` agar perubahan skenario/launch/script tersalin ke `install/muvec27_sim/`.

---

## 4. Cara Menjalankan Program

Selalu source workspace sebelum menjalankan perintah ROS 2:

```bash
source /home/kizzu/ros2_ws/install/setup.bash
```

### A. Menjalankan Simulasi 3D Full-Mission (Stonefish + Gamepad + HUD)

Launch file otomatis menyalakan `stonefish_simulator`, `joy_node`, `rov_controller.py`, dan `rov_hud.py` sekaligus:

- **Misi Round 1:**
  ```bash
  ros2 launch muvec27_sim round1.launch.py
  ```
- **Misi Final Round:**
  ```bash
  ros2 launch muvec27_sim final.launch.py
  ```

**Argumen opsional:**
```bash
ros2 launch muvec27_sim round1.launch.py \
  window_res_x:=1600 \
  window_res_y:=900 \
  rendering_quality:=low \
  use_hud:=true
```
- `window_res_x` / `window_res_y`: ukuran jendela Stonefish (default `1280×720`; turunkan ke `960×540` jika butuh FPS kamera lebih tinggi).
- `rendering_quality`: `low` (default), `medium`, atau `high`.
- `use_hud`: `true` (default) untuk membuka jendela HUD OpenCV; `false` untuk mematikannya.

### B. Kendali Cadangan Tanpa Gamepad (`/cmd_vel`)
Jika belum ada gamepad di `/dev/input/js0`, jalankan keyboard teleop di terminal lain:
```bash
source /home/kizzu/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### C. Menjalankan Simulasi Matematis 4-DOF (`muvec27_sim.py`)
```bash
cd /home/kizzu/ros2_ws
python3 muvec27_sim.py
```
Skrip akan mencetak ringkasan hasil karakterisasi dan misi, lalu menyimpan `muvec27_sim_results.json` serta plot lintasan `muvec27_sim_paths.png`.

---

## 5. Ringkasan Kontrol Gamepad & HUD

Mapping standar Linux XInput (`joy_node` → `/joy`):

| Kontrol | Fungsi |
|---|---|
| **Left Stick (Atas/Bawah, Kiri/Kanan)** | **Surge** (maju/mundur) & **Sway** (geser kiri/kanan) |
| **Right Stick (Kiri/Kanan, Atas/Bawah)** | **Yaw** (putar) & **Heave** (geser kedalaman target) |
| **D-Pad (Kiri/Kanan, Atas/Bawah)** | Gripper **Axis 1 (`arm_yaw`)** & **Axis 2 (`arm_pitch`)** |
| **LB / RB** | Gripper **Axis 3 (`gripper_jaw`)** — buka / tutup capit |
| **A / B** | Toggle **Depth Hold** / **Heading Hold** (default: ON) |
| **X / Y** | Makro **Putar 180°** / **Naik Cepat** (`0.45 m`, min kedalaman `0.35 m`) |
| **Start / Back** | Toggle **Lampu Depan & Bawah** / Reset posisi gripper |
| **Tombol `S` (di jendela HUD)** | Simpan snapshot kamera depan & bawah ke `snapshots/` |

Jika indeks tombol/stik gamepad berbeda, cek nilai mentah dengan `ros2 topic echo /joy` lalu sesuaikan di `_on_joy()` pada [src/muvec27_sim/scripts/rov_controller.py](src/muvec27_sim/scripts/rov_controller.py).

---

## 6. Topik & Service ROS 2 Utama

| Topik / Service | Tipe | Keterangan |
|---|---|---|
| `/rov/front_cam/image_color` | `sensor_msgs/msg/Image` | Stream kamera depan (`640×360`) |
| `/rov/bottom_cam/image_color` | `sensor_msgs/msg/Image` | Stream kamera bawah (`640×360`) |
| `/rov/imu` | `sensor_msgs/msg/Imu` | Data orientasi & gyro |
| `/rov/pressure` | `sensor_msgs/msg/FluidPressure` | Tekanan *gauge* untuk estimasi kedalaman |
| `/rov/odom` | `nav_msgs/msg/Odometry` | Posisi *ground-truth* ROV (NED) |
| `/rov/thruster_setpoints` | `std_msgs/msg/Float64MultiArray` | Gaya 6 thruster dalam Newton (`-20 .. +20 N`) |
| `/rov/servo_setpoints` | `sensor_msgs/msg/JointState` | Target sudut 3 joint gripper (`arm_yaw`, `arm_pitch`, `gripper_jaw`) |
| `/rov/joint_states` | `sensor_msgs/msg/JointState` | State aktual 3 joint gripper |
| `/rov/front_light/set_enabled` | `std_srvs/srv/SetBool` | Kontrol ON/OFF lampu depan |
| `/rov/bottom_light/set_enabled` | `std_srvs/srv/SetBool` | Kontrol ON/OFF lampu bawah |

---

## 7. Dokumentasi Terkait

- [panduan_muvec27_sim.md](panduan_muvec27_sim.md) — Panduan detail pengoperasian, debugging gamepad, dan catatan tuning performa (*gripper jiggling* & optimasi FPS kamera).
- [panduan_simulasi_stonefish_rov.md](panduan_simulasi_stonefish_rov.md) — Alur memasukkan desain CAD ROV (`.obj`/`.stl`, `<physical>` vs `<visual>`, buoyancy) ke Stonefish.
- [MUVEC27_Misi_dan_Penyelesaian.md](MUVEC27_Misi_dan_Penyelesaian.md) — Rincian aturan, poin, dan strategi misi MUVEC27.
- [rangkuman_percakapan.md](rangkuman_percakapan.md) — Riwayat build Stonefish/ROS 2 Lyrical dan ringkasan fundamental Stonefish.
