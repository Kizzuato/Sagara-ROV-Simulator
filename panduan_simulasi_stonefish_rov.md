# Panduan Simulasi ROV Full-Mission (MUVEC27) & Integrasi Desain CAD ke Stonefish + ROS 2

Dokumen ini menjadi panduan praktis sekaligus catatan fundamental untuk membawa desain ROV (yang masih berkembang) dan misi penuh [MUVEC27_Misi_dan_Penyelesaian.md](file:///home/kizzu/ros2_ws/MUVEC27_Misi_dan_Penyelesaian.md) / [muvec27_sim.py](file:///home/kizzu/ros2_ws/muvec27_sim.py) ke simulator fisika & visual **Stonefish v1.6 + ROS 2 Lyrical**.

---

## 1. Perbedaan Simulator Matematis (`muvec27_sim.py`) vs Stonefish + ROS 2

| Aspek | `muvec27_sim.py` (Baseline Python) | Stonefish + `stonefish_ros2` |
|---|---|---|
| Dinamika | Persamaan 4-DOF sederhana (surge, sway, heave, yaw) | Fisika 3D **6-DOF** (Bullet Physics 3.26) + hidrodinamika dari geometri 3D |
| Tumbukan & Gripper | Tidak ada (bola/bucket hanya diwakili perubahan `payload_bias`) | Tumbukan nyata antar bodi, lantai kolam, gerbang, bola, bucket, dan joint gripper |
| Kamera & Pencahayaan | Model analitik (`optics()`, `image_quality()`) | Render OpenGL real-time (kamera depan/bawah, lampu, atenuasi air Jerlov) |
| Kontrol & Komunikasi | Loop Python tunggal | Terdistribusi lewat topik & service **ROS 2** |

---

## 2. Catatan Penting: Format Model & Sistem Koordinat

1. **Tidak ada URDF Loader:** Stonefish & `stonefish_ros2` tidak memuat file `.urdf` / `.xacro`. Seluruh deskripsi dunia, robot, sensor, aktuator, dan topik ROS 2 ditulis dalam format XML `.scn`.
2. **Format Mesh 3D (`GeometryFileUtil.cpp`):** Stonefish hanya mendukung **`.obj`** dan **`.stl`** dalam satuan **meter** (jika CAD diekspor dalam milimeter, beri `scale="0.001"` atau skalakan dulu di Blender).
3. **Konvensi Sumbu Koordinat:**
   - `muvec27_sim.py` memakai posisi horizontal **ENU** (`x` kanan, `y` atas, `psi` CCW) dengan `z` positif ke bawah.
   - Stonefish memakai **NED (North-East-Down)**: `X` = depan/Utara, `Y` = kanan/Timur, `Z` = **bawah/kedalaman** (`Z = 0` permukaan air, `Z = 1.8` dasar kolam), sudut `rpy` dalam **radian**.
   - Pastikan sumbu arena dipetakan konsisten sebelum memindahkan koordinat waypoint `muvec27_sim.py` ke `.scn`.

---

## 3. Alur Memasukkan Desain CAD ROV ke Stonefish (Jika Desain Sudah Fix)

### Langkah 1 — Ekspor 2 Versi Mesh: `<physical>` vs `<visual>`

Di Stonefish (`ScenarioParser.cpp`), gaya apung (*buoyancy*), gaya seret air (*hydrodynamics*), dan tumbukan dihitung langsung dari mesh **`<physical>`**. Memasukkan mesh CAD berpoligon tinggi langsung ke `<physical>` akan membuat simulasi lambat dan rawan error volume.

- **Mesh `<physical>` (wajib untuk `type="model"`):** versi sederhana (*low-poly* / *watertight* / tanpa baut-lubang kecil), atau ganti saja dengan bentuk primitif (`box`, `cylinder`, `sphere`).
- **Mesh `<visual>` (opsional):** mesh CAD asli yang detail untuk tampilan GUI dan tangkapan kamera ROV.

Contoh di dalam `<external_part>`:

```xml
<external_part name="Frame" type="model" physics="submerged" buoyant="true">
    <physical>
        <mesh filename="frame_phy.obj" scale="1.0"/>
        <!-- Tambahkan <thickness value="0.003"/> jika mesh berupa cangkang/pelat tipis -->
        <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>
    </physical>
    <visual>
        <mesh filename="frame_vis.obj" scale="1.0"/>
        <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>
    </visual>
    <material name="Aluminium"/>
    <look name="rov_frame"/>
    <compound_transform xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>
</external_part>
```

### Langkah 2 — Rakit Massa, Buoyancy, dan Kestabilan (`<external_part>` vs `<internal_part>`)

Gunakan `<base_link name="Vehicle" type="compound" physics="submerged">` untuk menggabungkan semua komponen kaku ROV menjadi satu bodi:

- **`<external_part>`:** bagian luar yang berinteraksi dengan air dan tumbukan (rangka, bumper lunak, foam buoyancy, duct thruster).
- **`<internal_part>`:** komponen dalam (tabung elektronik kedap air, baterai, pemberat/ballast). Memberi **massa (`<mass value="..."/>`), inersia, dan gaya apung (`buoyant="true/false"`)** tanpa ikut dihitung sebagai drag/tumbukan luar.

**Aturan fisika penting untuk ROV MUVEC27:**
1. Sesuaikan massa total dan volume agar mendekati target (`< 10 kg` di rulebook; di `muvec27_sim.py`: `m = 9.0 kg`, `net_buoy = 1.0 N` sedikit positif agar ROV perlahan mengapung jika thruster mati).
2. Letakkan **Pusat Apung (CB)** sedikit **di atas Pusat Massa (CG)** — dalam sumbu `Z` NED yang mengarah ke bawah, komponen berat (baterai/pemberat) memiliki `Z` lebih besar daripada foam buoyancy — agar ROV stabil tegak secara alami (*restoring pitch/roll moment*).

### Langkah 3 — Pasang Thruster sesuai Tata Letak CAD

Ambil posisi (`xyz` meter) dan orientasi (`rpy` radian) relatif terhadap origin `Vehicle`.

Untuk tahap awal (sebelum memiliki kurva RPM propeler hasil uji tarik), gunakan `type="simple_thruster"` karena bisa langsung memakai batas gaya dalam Newton (`20.0 N` sesuai `Tmax` di `muvec27_sim.py`). Ketika sudah punya data propeler lengkap, bisa beralih ke `type="thruster"`.

```xml
<actuator name="ThrusterFrontRight" type="simple_thruster">
    <link name="Vehicle"/>
    <origin xyz="0.15 0.15 0.0" rpy="0.0 0.0 -0.7854"/>
    <specs inverted="false"/>
    <propeller right="true">
        <mesh filename="propeller.obj" scale="1.0"/>
        <material name="Neutral"/>
        <look name="propeller"/>
    </propeller>
    <limits max_positive_thrust="20.0" max_negative_thrust="20.0"/>
</actuator>
```

> **Penting:** Urutan definisi 6 thruster di XML menentukan indeks array `[0..5]` pada pesan `std_msgs/msg/Float64MultiArray` (rentang `-1.0` sampai `1.0`) yang dikirim lewat `/rov/thruster_setpoints`. Pastikan urutan ini cocok dengan matriks alokasi `B` di node kontrolmu.

### Langkah 4 — Pasang Sensor, Lampu, & Gripper

- **IMU & Pressure (untuk *heading hold* & *depth hold*):**
  ```xml
  <sensor name="imu" type="imu" rate="50.0">
      <link name="Vehicle"/>
      <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>
      <ros_publisher topic="/rov/imu"/>
  </sensor>

  <sensor name="pressure" type="pressure" rate="20.0">
      <link name="Vehicle"/>
      <origin xyz="0.0 0.0 0.0" rpy="0.0 0.0 0.0"/>
      <noise pressure="5.0"/>
      <ros_publisher topic="/rov/pressure"/>
  </sensor>
  ```
- **Kamera Depan & Kamera Bawah + Lampu LED:**
  - Kamera depan (`1920x1080`, `horizontal_fov` disesuaikan hasil refraksi air ~`82°` dari FOV udara `110°`) dan kamera bawah (`pitch` mengarah ke `+Z` bawah untuk kotak Start & QR).
  - `<light>` ditempatkan agak menyamping dari sumbu lensa kamera untuk mengurangi *backscatter* dan silau pada tiang nomor seri / QR code.
- **Gripper 1-DOF (untuk misi bola Final Round):**
  - Tambahkan `<link>` jari gripper, sambungkan ke `Vehicle` dengan `<joint type="revolute">` (`<origin>`, `<axis>`, `<limits>`), lalu kendalikan lewat `<actuator type="servo">` (referensi sintaks ada di [parser_test.scn](file:///home/kizzu/stonefish/Tests/Data/parser_test.scn#L40-L65)).

### Langkah 5 — Hubungkan Kontrol & Aktuator ke ROS 2

Di dalam tag `<robot>`, tambahkan tag ekstensi `stonefish_ros2` (lihat [robots.rst](file:///home/kizzu/ros2_ws/src/stonefish_ros2/docs/robots.rst)):

```xml
<ros_subscriber thrusters="/rov/thruster_setpoints" servos="/rov/servo_setpoints"/>
<ros_publisher thrusters="/rov/thruster_state" servos="/rov/joint_states"/>
```

*(Jika hanya memakai thruster tanpa servo, cukup pakai atribut `thrusters="..."` saja.)*

---

## 4. Arsitektur Simulasi Full-Mission MUVEC27

Sebaiknya dibuat dalam package ROS 2 terpisah (mis. `~/ros2_ws/src/muvec27_sim/`) dengan struktur modular:

```text
muvec27_sim/
├── data/                # mesh (.obj/.stl) & tekstur (serial.png, qr.png, start.png)
├── scenarios/
│   ├── rov.scn          # model ROV (placeholder primitif dulu -> nanti diganti CAD)
│   ├── round1.scn       # kolam + G1, G2, flare, pelampung, kotak Start/END + <include rov.scn>
│   └── final.scn        # kolam + tiang serial, 3 objek, bola, bucket, QR + <include rov.scn>
├── scripts/
│   ├── rov_controller.py   # adaptasi Controller (PID heading/depth) & allocate() dari muvec27_sim.py
│   ├── teleop_pilot.py     # input keyboard/joystick + makro putar 180° & naik cepat
│   ├── vision_helper.py    # OpenCV: overlay reticle, cek HSV 3 objek, deteksi QR code
│   └── mission_scorer.py   # pantau timer 5 menit, crossing gerbang, & topik <contact>
└── launch/
```

### Pemetaan Elemen Misi ke Fitur Stonefish

1. **Dasar kolam & Penalti Dasar (`PoolFloor`):** `<static name="PoolFloor" type="plane">` di `z = 1.8` + tag `<contact>` antara `PoolFloor` dan bodi ROV untuk mencatat durasi sentuhan dasar (`-5` di Round 1, `-10` jika `> 3 s` di Final).
2. **Round 1:**
   - Gerbang 1 & Gerbang 2: susunan pipa `<static type="cylinder">` + pelampung oranye.
   - Flare: `<static>`/`<dynamic>` + `<contact>` antara `Flare` dan ROV untuk validasi sentuhan `+10` poin.
   - Tether: `<cable>` (opsional) untuk mensimulasikan gaya hambat tarik tether.
3. **Final Round:**
   - Nomor seri & QR code: `<static>` dengan `<look texture="...png">`.
   - 3 objek (segitiga hijau, lingkaran merah, bintang kuning): objek `<static>` berwarna atau panel bertekstur.
   - Bola & Bucket: bola sebagai `<dynamic type="sphere">` (bisa diatur massa jenisnya untuk uji bola tenggelam vs mengapung) dan bucket dari dinding `<static>` berongga agar bola bisa masuk saat gripper dibuka.

---

## 5. Strategi Kerja Saat Desain ROV Belum Fix

Kamu tidak perlu menunggu gambar CAD selesai untuk mulai simulasi:
1. Buat **`rov.scn` versi placeholder** menggunakan primitif (`box` + `cylinder`) berukuran `≤ 45×45×45 cm`, massa `9 kg`, dan 6 thruster sesuai posisi di [muvec27_sim.py](file:///home/kizzu/ros2_ws/muvec27_sim.py).
2. Bangun arena `round1.scn` / `final.scn` serta node `rov_controller.py`, `teleop_pilot.py`, dan `vision_helper.py` dari sekarang.
3. Saat desain CAD ROV sudah final nanti, **cukup ganti isi `<external_part>`/`<internal_part>` dengan mesh `.obj`/`.stl` final dan update `xyz`/`rpy` pada thruster, kamera, serta gripper** di `rov.scn` — seluruh arena dan software ROS 2 tetap jalan tanpa perlu dibangun ulang.
