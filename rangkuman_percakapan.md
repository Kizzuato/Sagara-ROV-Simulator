# Rangkuman Percakapan: Menjalankan Stonefish dan stonefish_ros2 di ROS 2 Lyrical (Ubuntu 26.04)

## 1. Tujuan awal

Pengguna ingin menjalankan simulasi ROV bawah air dengan ROS 2 di laptop Ubuntu 26.04. Dari beberapa repo GitHub yang dibahas, tujuannya adalah memakai Stonefish sebagai simulator utama.

## 2. Repo yang dibahas

| Repo | Isi | Catatan |
|---|---|---|
| `EasternEdgeRobotics/rov-sim` | Simulasi ROV dengan Gazebo Harmonic | Ditulis untuk ROS 2 Jazzy dan Ubuntu 24.04. Lisensi Apache 2.0. |
| `AlePuglisi/MBARI-vehicles-sim-ros2` | Simulasi AUV/ROV MBARI dengan Stonefish (aktif) dan Gazebo (diarsipkan) | Bagian Stonefish tidak bergantung pada Gazebo, jadi lebih cocok untuk Lyrical. Ditulis untuk Jazzy. Lisensi MIT. |

## 3. Kesesuaian versi ROS 2

- **ROS 2 Jazzy** didesain untuk Ubuntu 24.04 (Noble) dan tidak didukung resmi di Ubuntu 26.04.
- **ROS 2 Lyrical Luth** adalah rilis LTS (Mei 2026) dan Tier 1 di Ubuntu 26.04. Gazebo yang direkomendasikan untuk Lyrical adalah Jetty, bukan Harmonic.
- Pengguna memakai **Ubuntu 26.04** dan **ROS 2 Lyrical**, sehingga bagian Gazebo di kedua repo tidak dipakai. Jalur yang dipilih adalah Stonefish.

## 4. Build library Stonefish (berhasil)

**Versi:** `v1.6` (tag di `~/stonefish`).

**Dependensi** (sesuai README): `libglm-dev`, `libsdl2-dev`, `libfreetype6-dev`.

**Error yang ditemui:** `std::find_if` tidak dikenali di beberapa file (`MaterialManager.cpp`, `GLSLShader.cpp`). Penyebabnya header `<algorithm>` tidak lagi tersedia secara implisit di GCC baru.

**Solusi yang dipakai:**

```
cd ~/stonefish/build
cmake -DCMAKE_CXX_FLAGS="-include algorithm" ..
make -j$(nproc)
sudo make install
```

Library terpasang di `/usr/local/lib/libStonefish.so`.

**Saran:** laporkan masalah ini ke repo upstream, karena pengguna Ubuntu 26.04 lain akan mengalaminya juga.

## 5. Build paket stonefish_ros2 (berhasil)

**Versi:** `v1.6`, sama dengan library Stonefish.

Perubahan yang diperlukan agar build berjalan di Lyrical:

1. **`ament_target_dependencies` tidak tersedia.** Fungsi ini dihapus di Lyrical. Ganti dengan `target_link_libraries` menggunakan target imported, misalnya `rclcpp::rclcpp`, `tf2::tf2`, `image_transport::image_transport`, `nav_msgs::nav_msgs`, `visualization_msgs::visualization_msgs`, dan `pcl_conversions::pcl_conversions`. Pemanggilan di executable juga dihapus.
2. **Header dan target yang hilang.** Ditambahkan `image_transport`, `nav_msgs`, `visualization_msgs`, dan `pcl_conversions`, karena include directory-nya tidak terbawa lagi.
3. **Nama fungsi berubah.** `rclcpp::get_logging_directory` diganti menjadi `rclcpp::get_log_directory` di `ROS2SimulationManager.cpp`.

Warning yang tersisa dan aman diabaikan:
- `TRANSFORM_BROADCASTER_HEADER_DEPRECATION` dari `tf2_ros`
- `get_package_share_directory` deprecated

**Hasil:** executable `stonefish_simulator` dan `stonefish_simulator_nogpu` terdaftar. Terminal dicek dengan `ros2 pkg executables stonefish_ros2`.

**Catatan:** setelah build, folder `install/stonefish_ros2` sempat tidak lengkap. Solusinya adalah menghapus `build/stonefish_ros2` dan `install/stonefish_ros2`, lalu build ulang.

## 6. Pengecekan lingkungan grafis

- `glxinfo | grep "OpenGL version"`: **4.6 (Compatibility Profile) Mesa 26.0.8**. Sudah memenuhi syarat minimal OpenGL 4.3.

## 7. Menjalankan simulasi

Executable `stonefish_simulator_nogpu` membutuhkan tiga argumen: folder data, file scenario, dan rate. Cara yang dipakai adalah lewat launch file:

```
ros2 launch stonefish_ros2 stonefish_simulator_nogpu.launch.py \
  simulation_data:=/home/kizzu/stonefish/Tests/Data \
  scenario_desc:=/home/kizzu/stonefish/Tests/Data/<nama_file>.scn
```

Scenario contoh tersedia di `~/stonefish/Tests/Data/`. Tidak ada scenario di `~/ros2_ws/src/stonefish_ros2`.

## 8. Masalah parsing scenario (urutan kejadian)

Setiap scenario yang dicoba gagal dengan alasan berbeda. Log parser ada di `~/.ros/log/stonefish_ros2_parser.log`.

| Scenario | Error di log | Penyebab | Status |
|---|---|---|---|
| `simple.scn` | `Actuator type 'light' not supported!` | Versi parser ini tidak mengenali `<actuator type="light">`. Lampu harus berupa elemen `<light>`. | Tidak dilanjutkan |
| `girona500auv_full.scn` | `Environment settings not defined!` | Blok `<environment>` tidak terbaca oleh parser. | Tidak dilanjutkan |
| `underwater_test.scn` | `Required attribute 'minimum_layer_thickness' of element 'water_layer' not defined` | Atribut wajib di `DVL.cpp`. Sumbernya dari robot GIRONA500 yang di-include. | Dipakai sebagai acuan |
| `girona500auv_fixed.scn` | Bertahap (lihat di bawah) | File hasil salinan dari `girona500auv_full.scn`. | Sedang dikerjakan |

Riwayat perbaikan `girona500auv_fixed.scn`:
1. Atribut `minimum_layer_size` diganti menjadi `minimum_layer_thickness` (sudah berhasil).
2. Blok `<environment>` awalnya ditambahkan di tempat yang salah. Di file asli, blok itu sudah ada di baris 319 tetapi berada **setelah** `</scenario>`. Tag `</scenario>` yang salah tempat sudah dihapus. Error berubah menjadi `Materials not defined!`.
3. File ini ternyata **fragmen robot GIRONA500**, bukan scenario lengkap. Masalah yang masih tersisa:
   - Blok `<materials>` belum ada. Definisi materials dapat disalin dari `underwater_test.scn` (baris 28 dan seterusnya).
   - Placeholder `$(arg robot_name)` dan `$(arg robot_position)` belum diisi dengan nilai literal.
   - Ada baris `-` yang tidak sengaja tertulis di antara sensor `acc` dan `imu_filter`.

Catatan tentang crash: setiap kali simulasi dihentikan dengan Ctrl+C, proses menampilkan `terminate called after throwing ... context cannot be slept with because it's invalid` (exit -6). Ini terjadi setelah parsing gagal atau setelah simulasi dihentikan, dan tidak dianggap sebagai masalah utama.

## 9. Status saat ini (diperbarui)

- Library Stonefish v1.6: **berhasil dibuild dan dipasang**.
- Paket stonefish_ros2 v1.6: **berhasil dibuild**, dengan executable yang terdaftar.
- Simulasi grafis (`stonefish_simulator`): **berhasil parsing dan berjalan normal** dengan skenario `girona500auv_fixed.scn`.
- Topik ROS 2 sensor/thruster: **belum ditambahkan** (`<ros_publisher>` / `<ros_subscriber>` belum dipasang di file `.scn`), sehingga baru `/tf`, `/rosout`, dan `/parameter_events` yang muncul.

## 10. Perbaikan lanjutan yang sudah dilakukan pada `girona500auv_fixed.scn`

1. Memindahkan blok `<environment>` ke bagian awal file (sebelum `<robot>`) dan menambahkan blok `<materials>` serta `<looks>` (mengacu pada `underwater_test.scn`).
2. Mengganti placeholder `$(arg robot_name)` menjadi `GIRONA500` dan `$(arg robot_position)` menjadi `0.0 0.0 1.0` (kedalaman 1 meter di sistem koordinat NED).
3. Menghapus baris `-` yang nyasar di antara sensor `acc` dan `imu_filter`.
4. Mengubah `<comm name="USBL" type="usbl" ...>` menjadi `type="simple_usbl"`. Di Stonefish `v1.6`, `type="usbl"` memakai `RealUSBL` (yang mewajibkan atribut `frequency` dan `baseline` serta format `<noise>` baru), sedangkan struktur tag di file ini adalah milik `SimpleUSBL` (`type="simple_usbl"`).
5. **Temuan penting `nogpu` vs grafis:**
   - Saat diuji dengan `stonefish_simulator_nogpu`, program crash (exit -6) sebelum menulis `stonefish_ros2_parser.log` dengan pesan terminal:
     `[CRITICAL] Not possible to use vision sensors in console simulation! Use graphical simulation if possible.`
   - Penyebabnya karena `girona500auv_fixed.scn` memiliki sensor `camera` (`proscilica`) dan `fls` yang butuh OpenGL.
   - Saat diuji dengan `stonefish_simulator` (grafis), parser selesai tanpa error (`[INFO] Parsing finished normally.`) dan Bullet Physics 3.26 berjalan (`Ready for running...`).

Perintah menjalankan simulasi grafis saat ini:

```bash
source /home/kizzu/ros2_ws/install/setup.bash
ros2 launch stonefish_ros2 stonefish_simulator.launch.py \
  simulation_data:=/home/kizzu/stonefish/Tests/Data \
  scenario_desc:=/home/kizzu/stonefish/Tests/Data/girona500auv_fixed.scn
```

## 11. Catatan penting

- Asisten sebelumnya tidak bisa mengakses file di laptop pengguna. Sekarang asisten bekerja langsung di workspace `/home/kizzu/ros2_ws` dan dapat membaca/mengedit file serta menjalankan perintah verifikasi.
- Untuk tes awal, `underwater_test.scn` dan `girona500auv_full.scn` tetap memerlukan penyesuaian sintaks yang sama (`minimum_layer_thickness`, `simple_usbl`, dan hapus `-` di `girona500auv_full.scn`) agar kompatibel dengan parser v1.6.

---

## 12. Fundamental Stonefish & `stonefish_ros2` (Panduan Memahami Dasar)

Bagian ini merangkum konsep inti agar tidak sekadar copy-paste atau mengandalkan AI saat membangun simulasi ROV sendiri.

### A. Arsitektur 2 Lapisan (Simulator vs ROS 2 Bridge)

1. **Stonefish Library (`~/stonefish`) — Mesin Simulasi C++ murni**
   - Tidak tahu apa-apa tentang ROS 2.
   - **Fisika:** Menggunakan **Bullet Physics** (`3.26` di setup ini) yang diperluas untuk robotika bawah air: gaya apung (*buoyancy*), gaya seret/hidrodinamika (*hydrodynamics*) yang dihitung langsung dari geometri 3D mesh/bentuk, massa & inersia, serta arus laut.
   - **Grafis (OpenGL):** Merender atmosfer, permukaan laut, penyerapan & hamburan cahaya bawah air (*Jerlov water type*), serta sensor berbasis rendering seperti kamera dan sonar pencitraan.

2. **`stonefish_ros2` (`~/ros2_ws/src/stonefish_ros2`) — Node Jembatan ROS 2**
   - Membungkus library Stonefish menjadi node ROS 2 (`stonefish_simulator` dan `stonefish_simulator_nogpu`).
   - Melakukan *subclassing* parser XML Stonefish lewat `ROS2ScenarioParser` untuk menambahkan ekstensi khusus ROS 2:
     - `$(find nama_paket)`: mencari path file di dalam package ROS 2 lain.
     - `$(param nama_param)`: membaca parameter dari launch file.
     - `<ros_publisher>`, `<ros_subscriber>`, `<ros_service>`: otomatis membuat topik dan service ROS 2 dari file `.scn` tanpa perlu menulis kode C++ atau compile ulang.

### B. Dua Mode Eksekusi: `stonefish_simulator` vs `stonefish_simulator_nogpu`

| Aspek | `stonefish_simulator` (Grafis / GPU) | `stonefish_simulator_nogpu` (Console / Tanpa GPU) |
|---|---|---|
| Jendela OpenGL | Ada (menampilkan visual 3D) | Tidak ada (berjalan di terminal saja) |
| Argumen CLI | `<data_path> <desc_path> <rate> <res_x> <res_y> <quality>` | `<data_path> <desc_path> <rate>` |
| Sensor Vision (`camera`, `fls`, `msis`, `sss`) | **Didukung** | **Dilarang** (memicu `[CRITICAL]` error dan abort) |
| Sensor Non-Vision (`imu`, `dvl`, `pressure`, `gps`, `odometry`) | Didukung | Didukung |
| Contoh skenario bawaan | `girona500auv_fixed.scn` | `console_test.scn` + `girona500auv_console.scn` |

### C. Sistem Koordinat & Satuan di Stonefish

- **Koordinat Dunia (NED — North-East-Down):**
  - `X` = Utara / arah depan (*North / Surge*)
  - `Y` = Timur / arah kanan (*East / Sway*)
  - `Z` = **Bawah / kedalaman (*Down / Heave*)**
  - Permukaan air berada di `Z = 0.0`. Jadi `Z = 1.0` berarti 1 meter **di bawah air**, sedangkan `Z = -5.0` berarti 5 meter **di udara**!
- **Orientasi `rpy`:** Roll, Pitch, Yaw dalam **radian** (mis. `1.5708` atau `1.571` ≈ 90°, `3.1416` ≈ 180°).
- **Satuan Fisika:** SI (meter, kilogram, detik, Pascal, Newton).

### D. Anatomi File Scenario (`.scn`)

Dalam `ScenarioParser.cpp`, parser membaca blok-blok utama XML berikut secara berurutan:

1. `<solver>` *(opsional)*: Pengaturan thread fisika, misalnya `<multithreading max_physics_threads="8"/>`.
2. `<environment>` *(wajib)*:
   - `<ned latitude="..." longitude="..."/>`: Koordinat geografis untuk GPS & matahari.
   - `<ocean>`: Densitas air, kejernihan air (`jerlov`), tinggi gelombang, dan arus laut (`uniform` atau `jet`).
   - `<atmosphere>`: Posisi matahari (`azimuth`, `elevation`).
3. `<materials>` *(wajib)*: Daftar bahan (`density` menentukan berat & daya apung, `restitution` menentukan pantulan tumbukan) serta `<friction_table>` (koefisien gesek statis & dinamis antar pasangan material).
4. `<looks>` *(opsional di grafis)*: Tampilan visual (warna `rgb`/`gray`, `roughness`, `metalness`, `texture`). Tidak memengaruhi fisika.
5. **Isi Dunia** *(opsional)*:
   - `<static>`: Benda diam seperti dasar laut (`type="plane"`), tangki, pipa, terumbu.
   - `<dynamic>`: Benda bebas yang terkena fisika & arus (mis. pelampung/bola).
   - `<animated>`: Benda bergerak mengikuti lintasan/keypoint.
   - `<cable>`: Kabel/tether yang terikat ke dunia, body dinamis, atau robot.
6. `<robot>` *(opsional)*:
   - **Body & Kinematic Tree:** Dimulai dari `<base_link>` (dan link lain yang terhubung lewat `<joint>`). Pada `type="compound"`, satu link dirakit dari:
     - `<external_part>`: Bagian luar (mesh lambung, duct thruster) yang berinteraksi dengan air (gaya hambat/hidrodinamika) dan tumbukan.
     - `<internal_part>`: Bagian dalam (tabung baterai, elektronik) yang menyumbang massa, inersia, dan gaya apung (`buoyant="true/false"`) tanpa ikut tabrakan luar.
   - **Sensor (`<sensor>`):** Dipasang ke `<link name="..."/>` dengan `<origin xyz="..." rpy="..."/>`.
   - **Aktuator (`<actuator>`):** Misalnya `type="thruster"` (punya posisi baling-baling, dinamika rotor, dan model thrust) atau `type="servo"`.
   - **Lampu & Komunikasi:** `<light>` dan `<comm>` (mis. `simple_usbl`).
   - **Posisi Awal:** `<world_transform xyz="..." rpy="..."/>`.
7. **Modularitas (`<include>`):**
   - File `.scn` yang baik biasanya memisahkan **model robot** (seperti `girona500auv_console.scn`) dan **scene lingkungan** (seperti `console_test.scn` atau `underwater_test.scn`) yang memanggil `<include file="..."><arg name="..." value="..."/></include>`.

### E. Cara Kerja Integrasi ke ROS 2 (Agar Robot Bisa Dikontrol & Dibaca)

Secara default, tag Stonefish murni hanya menjalankan fisika internal. Agar terhubung ke ROS 2, tambahkan tag ekstensi dari `stonefish_ros2`:

1. **Membaca Sensor (`<ros_publisher>` di dalam `<sensor>`):**
   ```xml
   <sensor name="imu_filter" type="imu" rate="20.0">
       <link name="Vehicle"/>
       <origin rpy="0.0 0.0 0.0" xyz="0.0 0.0 0.0"/>
       <ros_publisher topic="/rov/imu"/>
       <!-- opsional: service std_srvs/srv/SetBool untuk on/off sensor -->
       <ros_service set_enabled="/rov/imu/enable"/>
   </sensor>
   ```
   Tipe pesan ROS 2 per jenis sensor (dari `docs/sensors.rst`):
   - `odometry` → `nav_msgs/msg/Odometry`
   - `imu` → `sensor_msgs/msg/Imu`
   - `pressure` → `sensor_msgs/msg/FluidPressure`
   - `dvl` → `stonefish_ros2/msg/DVL` (+ atribut opsional `altitude_topic` → `sensor_msgs/msg/Range`)
   - `gps` → `sensor_msgs/msg/NavSatFix`
   - `camera` → `sensor_msgs/msg/Image` & `sensor_msgs/msg/CameraInfo`
   - `fls` → `sensor_msgs/msg/Image`

2. **Menggerakkan Thruster (`<ros_subscriber>` & `<ros_publisher>` di dalam `<robot>`):**
   ```xml
   <robot name="GIRONA500" fixed="false" self_collisions="false">
       <!-- link, sensor, thruster, dll. -->
       <ros_subscriber thrusters="/rov/thruster_setpoints"/>
       <ros_publisher thrusters="/rov/thruster_state"/>
   </robot>
   ```
   - `/rov/thruster_setpoints` bertipe `std_msgs/msg/Float64MultiArray`: panjang array **harus sama dengan jumlah thruster** pada robot (di GIRONA500 ada 5 thruster, sesuai urutan definisi di XML). Tiap elemen bernilai **`-1.0` sampai `1.0`** (proporsional terhadap kecepatan putar maksimum propeller; `0.0` = diam, tanda negatif/positif = arah putar).
   - `/rov/thruster_state` bertipe `stonefish_ros2/msg/ThrusterState` (berisi setpoint, kecepatan putar, thrust, dan torsi aktual).
   - Jika robot juga punya servo/lengan, atribut `servos="..."` digabung pada tag `<ros_subscriber>` / `<ros_publisher>` yang sama (memakai `sensor_msgs/msg/JointState`).

3. **Service Bawaan Node Simulator:**
   - `enable_currents` dan `disable_currents` (`std_srvs/srv/Trigger`) untuk menyalakan/mematikan arus laut saat simulasi berjalan.

### F. Checklist Cara Debug Mandiri Jika Simulasi Gagal

1. **Jalankan binary langsung atau cek output terminal dulu** jika proses mati cepat (`exit -6`) — error fatal di luar parser (mis. sensor vision di mode `nogpu`, atau path argumen salah) tampil di terminal, bukan di `stonefish_ros2_parser.log`.
2. **Cek log parser & timestamp-nya:**
   ```bash
   ls -l ~/.ros/log/stonefish_ros2_parser.log
   cat ~/.ros/log/stonefish_ros2_parser.log
   ```
   Pastikan jam modifikasi file log sesuai dengan waktu percobaan terakhir.
3. **Jika parser error di atribut XML:** Cek langsung implementasi sensor/aktuator/komunikasi yang bersangkutan di `~/stonefish/Library/src/` (fungsi `GetConstructInfo()`), karena setiap kelas C++ di Stonefish mendeklarasikan nama elemen dan atribut wajib/opsionalnya secara eksplisit di sana.
4. **Cek daftar topik & tipe pesan aktif di ROS 2 saat simulasi berjalan:**
   ```bash
   ros2 topic list -t
   ```
