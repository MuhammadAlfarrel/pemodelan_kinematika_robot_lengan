# Konteks Proyek untuk AI Penulis Buku Magang

> Dokumen ini ditulis untuk **asisten AI (Claude Desktop)** yang membantu menulis **buku/laporan magang**.
> Bacalah seluruhnya sebelum menulis. Semua fakta di sini diambil dari kode di folder ini dan dari hasil
> menjalankannya pada 21 Desember 2026. Jika sesuatu tidak tercantum di sini atau di kode, **tanyakan kepada
> penulis (mahasiswa)**. Jangan mengarang.

---

## 0. Aturan menulis untuk AI

1. **Bahasa**: Bahasa Indonesia baku untuk laporan akademik. Istilah teknis boleh tetap dalam bahasa Inggris
   dan dicetak miring saat pertama muncul (*forward kinematics*, *joint*, *end effector*, *digital twin*).
2. **Jangan mengarang data.** Tidak ada data pengujian kuantitatif dengan servo asli untuk bagian ini.
   Angka yang boleh dipakai hanya yang tercantum di Bagian 9 (hasil uji simulasi dan unit test).
   Hasil uji di perangkat keras (galat mm, waktu tempuh, dll.) **harus diminta dari penulis**.
3. **Jangan menyebut metode yang tidak dipakai kode.** FK di kode **tidak** memakai tabel Denavit–Hartenberg.
   FK memakai perkalian matriks transformasi homogen yang dibaca langsung dari URDF (Bagian 5). Jika buku
   ingin menyajikan tabel DH, tulis sebagai analisis tambahan dan cocokkan hasilnya dengan contoh angka di Bagian 9.
4. **Ruang lingkup magang hanya**: (a) URDF robot + gripper, (b) kontrol posisi (*position control*),
   (c) GUI Forward/Inverse Kinematics, (d) *digital twin* dengan servo Dynamixel H54-100.
   **Jangan** membahas Social Force Model (SFM), dinamika/kontrol torsi, arena pick-and-place, kamera, atau
   dua robot. Semua itu milik Tugas Akhir, bukan bagian magang, dan sengaja dihapus dari folder ini.
5. Saat menyebut file, pakai jalur relatif dari folder `magang/`, misalnya
   `src/manipulator_kinematics/src/chain_kinematics.cpp`.
6. Bedakan dengan jelas **yang sudah diuji** dan **yang belum** (Bagian 10).

---

## 1. Ringkasan satu paragraf

Sistem ini mengendalikan lengan robot **Manipulator Pro** (6 sendi putar + gripper 2 jari) berbasis
**ROS 2 Humble**. Model robot ditulis dalam **URDF/xacro**. Robot dikendalikan dengan **ros2_control**
memakai **interface posisi** untuk semua sendi. Sendi yang sudah memiliki aktuator memakai servo **Dynamixel H54-100**
dalam **Position Mode (Operating Mode 3)**, sedangkan sendi yang belum memiliki aktuator disimulasikan
(*mock*). Pengguna memberi perintah lewat **GUI (Python/Qt)** yang memiliki tab **Forward Kinematics** dan
**Inverse Kinematics**. Semua perhitungan kinematika dilakukan oleh node **C++ `kinematics_tool`** dengan
pustaka **Eigen**. Gerakan robot dicerminkan ke simulator **Gazebo** sebagai **digital twin** visual.

---

## 2. Perangkat lunak dan perangkat keras

| Komponen | Keterangan |
|---|---|
| Sistem operasi | Ubuntu 22.04, ROS 2 **Humble** |
| Simulator | Gazebo (Ignition **Fortress**) melalui `ros_gz_sim`, `gz_ros2_control` |
| Kontrol | `ros2_control`: `controller_manager`, `joint_trajectory_controller`, `joint_state_broadcaster` |
| Kinematika | C++17 + **Eigen3**, pembaca URDF `urdf` (urdfdom) |
| GUI | Python 3, `rclpy`, Qt (`python_qt_binding`) |
| Visualisasi | RViz2 (sumbu frame), Gazebo (digital twin) |
| Aktuator | **Dynamixel H54-100** (ROBOTIS, seri Dynamixel PRO), protokol 2.0 |
| Antarmuka USB | **U2D2** (chip FTDI), baud rate **1.000.000** |
| Driver | `dynamixel_hardware_interface` (plugin ros2_control resmi dari ROBOTIS) |

Parameter servo H54-100 yang dipakai (file `src/Manipulator_Pro_Gripper_Parent_description/urdf/Manipulator_Pro_Gripper_Parent.dynamixel.xacro`):

| Parameter | Nilai | Arti |
|---|---|---|
| Operating Mode | 3 | Position Control Mode: servo menjalankan PID posisinya sendiri |
| Profile Velocity | 2900 (satuan 0,01 rpm) | 29 rpm ≈ 3,04 rad/s, batas kecepatan profil gerak |
| Return Delay Time | 0 | Respons secepat mungkin |
| Resolusi | 1.003.846 langkah per putaran | konversi posisi raw ↔ radian |
| Min/Max Position Limit Rev 6 | ±493.557 raw (≈ ±177°) | pengaman di dalam servo |
| Min/Max Position Limit Rev 7 | ±256.539 raw (≈ ±92°) | pengaman di dalam servo |
| `disable_torque_at_init` | true | torsi servo mati saat driver mulai, lalu diaktifkan oleh driver |
| ID servo | Rev 6 = 1, Rev 7 = 2, Rev 8 = 3, Rev 9 = 4, Rev 10 = 5, Rev 19 = 6 | |

**Gripper (Rev 17, Rev 18) belum memiliki servo** dan selalu disimulasikan (*mock*).

---

## 3. Struktur folder

```
magang/
├── README.md                    panduan pemakaian untuk manusia (build, run, GUI)
├── KONTEKS_UNTUK_AI.md          dokumen ini
├── DESAIN_SISTEM.md             desain sistem mode sim & hybrid (diagram Mermaid), sumber bab perancangan
└── src/
    ├── Manipulator_Pro_Gripper_Parent_description/   (paket ament_python)
    │   ├── urdf/Manipulator_Pro_Gripper_Parent.xacro           model robot: link, joint, batas, inersia
    │   ├── urdf/Manipulator_Pro_Gripper_Parent.dynamixel.xacro ros2_control servo H54-100 (Position Mode)
    │   ├── urdf/Manipulator_Pro_Gripper_Parent.hybrid_mock.xacro ros2_control joint mock (interface posisi)
    │   ├── urdf/Manipulator_Pro_Gripper_Parent.ros2control      ros2_control Gazebo cermin (namespace /sim)
    │   ├── urdf/Manipulator_Pro_Gripper_Parent.gazebo           material/gesekan link untuk Gazebo
    │   ├── urdf/materials.xacro
    │   ├── meshes/*.stl                                         bentuk 3D tiap link (hasil ekspor CAD)
    │   ├── config/ros2_controllers_position.yaml               arm_controller + gripper_controller
    │   ├── config/ros2_controllers_mirror.yaml                 controller Gazebo cermin
    │   ├── config/ros_gz_bridge_gazebo.yaml                     jembatan /clock Gazebo → ROS
    │   ├── config/frames.rviz                                   tampilan RViz sumbu XYZ tiap frame
    │   ├── config/99-u2d2-latency.rules                         aturan udev latensi USB U2D2 = 1 ms
    │   └── launch/display.launch.py                             lihat URDF + slider joint di RViz
    ├── manipulator_kinematics/   (paket ament_cmake, C++)
    │   ├── include/manipulator_kinematics/kinematics_solver.hpp antarmuka solver + opsi IK
    │   ├── include/manipulator_kinematics/chain_kinematics.hpp
    │   ├── src/chain_kinematics.cpp      FK, Jacobian, IK (inti matematika, tanpa ROS)
    │   ├── src/urdf_chain_loader.cpp     membangun rantai kinematika dari URDF
    │   ├── src/kinematics_tool_node.cpp  node ROS: layanan untuk GUI + kirim trajectory + verifikasi
    │   ├── config/kinematics.yaml        parameter node
    │   └── test/test_chain_kinematics.cpp unit test gtest (10 kasus)
    └── manipulator_twin/          (paket ament_python)
        ├── manipulator_twin/gui/main_window.py   GUI: tab FK, tab IK, kotak validasi, log
        ├── manipulator_twin/twin_bridge.py       /joint_states master → robot Gazebo
        ├── launch/twin_bringup.launch.py         satu perintah untuk seluruh sistem
        └── launch/gui.launch.py                  GUI + kinematics_tool
```

Driver `dynamixel_hardware_interface` disalin manual oleh penulis ke `src/` dan tidak dibahas isinya.

---

## 4. Model robot (URDF)

- Robot dibaut ke lantai: joint tetap `world_fixed_joint` (`world` → `base_link`), offset
  (−0,000098; 0,027365; −0,036704) m.
- Rantai lengan berisi 6 sendi putar (*revolute*). Gripper dua jari (Rev 17, Rev 18) terpasang di `gripper_base_1`.
- Nama sendi mengikuti hasil ekspor CAD ("Revolute 6" dst.). **Nomor tersebut bukan urutan sendi.**
  Urutan dari pangkal ke ujung: **Rev 6 → 7 → 8 → 9 → 10 → 19**. Di buku boleh disebut sendi 1–6.

Tabel sendi (dari URDF; posisi frame dihitung pada semua sudut = 0):

| Sendi buku | Nama URDF | Parent → Child | Origin xyz (m) terhadap parent | Sumbu putar | Batas (°) | Posisi frame di `world` saat q = 0 (m) | Fungsi |
|---|---|---|---|---|---|---|---|
| 1 | Revolute 6 | base_link → base_link_upper_1 | (0; −0,027265; 0,200704) | (0, 0, −1) | −175 s/d 175 | (0,000; 0,000; 0,164) | putar pangkal (*waist*) |
| 2 | Revolute 7 | base_link_upper_1 → arm_link_1_1 | (0; 0,069; 0,033) | (0, 1, 0) | −90 s/d 90 | (0,000; 0,069; 0,197) | bahu (*shoulder*) |
| 3 | Revolute 8 | arm_link_1_1 → arm_link_2_1 | (0,029998; −0,0121; 0,263498) | (0, 1, 0) | 0 s/d 175 | (0,030; 0,057; 0,461) | siku (*elbow*) |
| 4 | Revolute 9 | arm_link_2_1 → arm_link_3_1 | (−0,03; −0,057; 0,227) | (0, 0, −1) | −180 s/d 180 | (0,000; 0,000; 0,688) | putar lengan bawah (*forearm roll*) |
| 5 | Revolute 10 | arm_link_3_1 → arm_link_4_1 | (0,0001; 0,057; 0,033) | (0, 1, 0) | −90 s/d 90 | (0,000; 0,057; 0,721) | tekuk pergelangan (*wrist pitch*) |
| 6 | Revolute 19 | arm_link_4_1 → gripper_base_1 | (0; −0,057; 0,159) | (0, 0, 1) | −180 s/d 180 | (0,000; 0,000; 0,880) | putar pergelangan (*wrist roll*) |
| – | Revolute 17 / 18 | gripper_base_1 → gripper_left_1 / gripper_right_1 | lihat URDF | (±1, 0, 0) | −7 s/d 15 | – | jari gripper |

Catatan:
- Semua `rpy` origin bernilai 0. Artinya semua frame link sejajar dengan `world` saat q = 0, dan robot berdiri tegak lurus ke atas.
- **Frame sebuah sendi = frame link anaknya.** Di RViz, frame `arm_link_1_1` adalah frame sendi 2, dan seterusnya.
- Batas bawah Rev 8 adalah 0° pada robot master. Pada model Gazebo batasnya −11,5° (−0,2 rad) supaya pengikut tidak macet di batas.
- **End effector / TCP** (*Tool Center Point*) = titik pada sumbu +Z `gripper_base_1` sejauh
  `gripper_tip_z − tcp_setback` = 0,1211 − 0,015 = **0,1061 m** dari frame `gripper_base_1`.
  Artinya TCP berada 1,5 cm di belakang ujung jari (diukur dari file STL). Sumbu +Z `gripper_base_1` adalah
  **sumbu pendekatan** (*approach axis*) gripper.

---

## 5. Forward Kinematics (FK)

File: `src/manipulator_kinematics/src/chain_kinematics.cpp`, fungsi `ChainKinematics::forward`.

1. Saat node menerima `/robot_description`, `urdf_chain_loader.cpp` menelusuri URDF dari `tip_link`
   (`gripper_base_1`) ke `root_link` (`world`). Setiap sendi putar disimpan sebagai `JointSpec`:
   transformasi origin tetap (*fixed joint* di antaranya digabungkan), vektor sumbu, dan batas sudut.
2. FK adalah perkalian berantai matriks transformasi homogen 4×4:

   T_world_TCP(q) = ∏ᵢ [ T_originᵢ · Rot(axisᵢ, qᵢ) ] · T_tail · Trans(0, 0, 0,1061)

   - `Rot(axis, q)` adalah rotasi sumbu–sudut (*axis-angle*, `Eigen::AngleAxisd`).
   - `T_tail` adalah transformasi tetap setelah sendi terakhir (identitas pada robot ini).
3. Keluaran FK untuk GUI (topik `/kin/fk_result`), dalam urutan:
   `[x, y, z, roll, pitch, yaw, tilt, in_limits]`
   - x, y, z dalam meter, di frame `world`.
   - roll = atan2(R₃₂, R₃₃), pitch = asin(−R₃₁), yaw = atan2(R₂₁, R₁₁), dalam derajat (konvensi RPY / ZYX).
   - tilt = acos(−R₃₃) adalah sudut antara sumbu pendekatan gripper dan arah −Z world.
     Nilai 0° berarti gripper menghadap tepat ke bawah.
   - in_limits bernilai 1 jika semua sudut ada di dalam batas sendi, 0 jika tidak.

**Jacobian geometrik** (6×6, fungsi `jacobian`) untuk setiap sendi i:
kolom linear Jvᵢ = zᵢ × (p_e − pᵢ), kolom angular Jωᵢ = zᵢ.
zᵢ adalah sumbu sendi di frame world, pᵢ posisi sendi, dan p_e posisi TCP. Jacobian ini diuji terhadap turunan numerik
(beda hingga) di unit test.

---

## 6. Inverse Kinematics (IK)

File: `chain_kinematics.cpp`, fungsi `solveFrom`, `inverse`, `inverseAll`. Metode: **numerik iteratif
*Damped Least Squares* (DLS / Levenberg–Marquardt)** dengan banyak tebakan awal (*multi-seed*).
Kode **tidak** memakai solusi analitik (closed-form).

Setiap iterasi:
1. Hitung FK dari q sekarang. Galat posisi e_p = p_target − p(q).
2. Hitung galat orientasi e_o sesuai mode:
   - **Posisi saja** (`kPositionOnly`, GUI mode 0): hanya 3 baris posisi yang dipakai.
   - **Gripper menghadap bawah, yaw bebas** (`kToolDown`, GUI mode 1): e_o adalah vektor rotasi yang memutar sumbu
     pendekatan **a** ke −Z. Baris angular Jacobian diproyeksikan dengan P = I − aaᵀ sehingga putaran
     di sekitar **a** (yaw) dibiarkan bebas.
   - **Menghadap bawah + yaw tertentu** (`kFullPose`, GUI mode 2): orientasi target
     R = Rz(yaw) · Rx(180°), dan e_o diambil dari sudut-sumbu (R_target · R(q)ᵀ).
3. Galat dan baris orientasi Jacobian diberi bobot w = 0,2.
4. Langkah DLS: Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e, dengan **λ = 0,05**.
5. Norma Δq dibatasi maksimal 0,2 rad per iterasi. Hasilnya dijepit ke batas sendi (*clamp*).
6. Iterasi berhenti jika galat posisi < 0,1 mm (1e-4 m) dan galat orientasi < 0,001 rad, atau setelah 150 iterasi.

Mencari banyak solusi (`inverseAll`, dipakai GUI):
- Mode 1 (yaw bebas): yaw dicoba tiap **45°** (8 arah). Untuk setiap arah dicoba **8 seed** (`ik_seeds_per_yaw`):
  seed pertama adalah pose robot sekarang, sisanya acak di dalam batas sendi. Totalnya 64 percobaan.
- Mode 0 dan 2: **32 seed** (`ik_seeds`).
- Solusi yang berbeda < 0,25 rad (norma maksimum) dari solusi yang sudah ada dianggap duplikat.
- Solusi diurutkan dari yang **paling dekat dengan pose robot sekarang** dan dibatasi maksimal **16** (`ik_max_solutions`).
- Kolom tabel GUI per solusi: q1..q6, galat posisi (mm), galat orientasi (°), yaw (°), dan "jarak"
  (perubahan sendi terbesar dari pose sekarang, °). GUI juga memberi catatan "pergelangan terbalik"
  (|q4| > 90°) atau "lengan menghadap belakang".
- Jika tidak ada solusi, GUI menulis "TIDAK ADA solusi: titik di luar jangkauan atau batas sendi".

---

## 7. Kontrol posisi dan alur perintah gerak

```
GUI "Kirim ke robot"  ──/kin/move_joints [q1..q6 rad]──▶ kinematics_tool
kinematics_tool:
  1. tolak jika ada sudut di luar batas sendi (pesan ke log GUI)
  2. durasi = max(min_move_time = 2 s, Δq_maks / joint_speed (0,5 rad/s))
  3. trajectory profil minimum-jerk: s(τ) = 10τ³ − 15τ⁴ + 6τ⁵, satu titik tiap 0,1 s
     (posisi + kecepatan)
  4. kirim action FollowJointTrajectory ke /arm_controller/follow_joint_trajectory
arm_controller (joint_trajectory_controller, 100 Hz, interface POSITION):
  menginterpolasi trajectory → command posisi tiap sendi
  ├─ sendi dengan servo: dynamixel_hardware_interface → Goal Position → servo H54-100 (PID internal servo)
  └─ sendi mock: mock_components/GenericSystem (posisi = perintah)
joint_state_broadcaster → /joint_states (posisi encoder / mock)
kinematics_tool (setelah gerak selesai + settle_time 1 s): verifikasi
```

- `arm_controller`: Rev 6, 7, 8, 9, 10, 19. Toleransi goal 0,03 rad per sendi. Toleransi lintasan 0,2 rad (Rev 6/7) dan
  0,1 rad (sendi lain). `goal_time` 5 s. `open_loop_control: true`.
- `gripper_controller`: Rev 17, 18 (interface posisi).
- **Verifikasi** setelah bergerak (dilaporkan ke log GUI dan `/kin/status`):
  1. TCP terukur dihitung dengan FK dari `/joint_states`.
  2. Galat posisi (mm) dan orientasi (°) terhadap target diukur.
  3. Galat tiap sendi dihitung.
  4. **Silang-cek FK**: posisi flange hasil FK sendiri dibandingkan dengan TF dari `robot_state_publisher`.
     Selisih < 1 mm berarti "FK sendiri cocok".

  Toleransi default: posisi 5 mm, orientasi 3°.

---

## 8. Digital twin dan mode operasi

Arsitektur **master–cermin**:

- **MASTER** adalah satu `ros2_control_node` (jam dinding). Hanya master yang memerintah robot, dan hanya master
  sumber `/joint_states`.
- **Cermin (Gazebo)** adalah robot yang sama di namespace `/sim` (hanya robot, tanpa arena), dengan controller
  `twin_follower` (`JointGroupPositionController`, 1000 Hz).
- **`twin_bridge`** menerima setiap pesan `/joint_states` master dan langsung meneruskannya sebagai perintah posisi ke
  `/sim/twin_follower/commands`. Saat pertama tersambung, node ini menyinkronkan dengan transisi halus 2 s
  (kurva smoothstep).
  - Status yang dipublikasikan di `/twin/status`: `MENUNGGU_MASTER`, `SINKRONISASI`, `LIVE`, `MASTER_HILANG` (timeout 0,5 s).
  - Laporan status berisi laju master (Hz), latensi rata-rata/maks (ms), selisih sudut lengan Gazebo terhadap master (°),
    dan status gripper.
  - Selisih per sendi dipublikasikan di `/twin/sync_error`.

| Mode (`mode:=`) | `hardware_joint_count` | Servo asli | Mock |
|---|---|---|---|
| `sim` | 0 | – | semua sendi |
| `hybrid` | 2 | Rev 6, Rev 7 | Rev 8, 9, 10, 19, gripper |
| `real` | 6 | Rev 6–10, 19 | gripper |

Jenis kontrol tidak berubah di semua mode (selalu position). Yang berubah hanya plugin perangkat keras di
bawah ros2_control. Dengan begitu GUI, kinematics_tool, dan controller **sama persis** antara simulasi dan robot asli.

---

## 9. Hasil yang sudah terverifikasi (boleh dikutip)

Diuji pada 21 Desember 2026 di PC penulis:

**Unit test** (`colcon test --packages-select manipulator_kinematics`): **11 test, 0 error, 0 failure**.
Rinciannya 10 kasus gtest dan 1 entri hasil gabungan colcon. Kasus gtest:
FK pose nol, FK pose referensi, Jacobian vs beda hingga, IK bolak-balik (posisi saja),
IK gripper-ke-bawah titik terjangkau, IK titik tak terjangkau gagal, IK full-pose sesuai yaw,
`inverseAll` memberi solusi berbeda dan valid, `inverseAll` posisi saja, TCP offset sepanjang sumbu pendekatan.
(Catatan: unit test memakai model referensi tersendiri yang sedikit berbeda dari URDF. Angka contoh di bawah
berasal dari node yang berjalan dengan URDF asli.)

**Contoh FK (keluaran `/kin/fk_result` dari node yang berjalan, URDF asli):**

| q1..q6 (°) | X (m) | Y (m) | Z (m) | Roll, Pitch, Yaw (°) | Tilt (°) |
|---|---|---|---|---|---|
| 0, 0, 0, 0, 0, 0 | 0,0000 | 0,0000 | 0,9856 | 0, 0, 0 | 180 (gripper menghadap atas) |
| 0, 45, 70, 0, 65, 0 | 0,4557 | 0,0000 | 0,0142 | 180, 0, 180 | 0 (menghadap bawah) |

**Contoh IK:** target (0,30; 0,25; 0,12) m, mode gripper menghadap bawah, yaw bebas → **16 solusi**.
Solusi pertama (paling dekat dengan pose nol):
q = (−39,8°; 23,5°; 82,3°; 0,0°; 74,3°; −5,2°), galat posisi 0,086 mm, galat orientasi 0,038°.
(q1 bernilai negatif karena sumbu Rev 6 adalah −Z, sedangkan azimut target atan2(0,25; 0,30) = +39,8°.)

**Uji sistem mode `sim`** (Gazebo tanpa jendela):
- `joint_state_broadcaster`, `arm_controller`, `gripper_controller` aktif.
- Perintah `/kin/move_joints` [0,5; 0,3; 0,8; 0; 0,5; 0] rad membuat `/joint_states` master mencapai nilai tersebut.
- Robot Gazebo mengikuti. `/twin/status`: `LIVE | master 100 Hz, latensi rata2 0,41 ms maks 0,84 ms | selisih Gazebo lengan maks 0,00 deg`.
- Jendela GUI terbuka.

**Verifikasi xacro:** pada ketiga mode, 8 sendi memakai `command_interface position` dan tidak ada interface
velocity. Pada `hybrid` 2 servo, dan pada `real` 6 servo, semuanya diset `Operating Mode 3`.

---

## 10. Yang BELUM diuji atau diverifikasi (jangan ditulis seolah sudah)

- Mode **`hybrid`** dan **`real`** dengan servo asli **belum diuji ulang dari folder magang ini**. Folder ini
  hasil salinan dari workspace Tugas Akhir. Mode hybrid pernah dipakai di workspace TA, tetapi data ujinya tidak ada di sini.
  **Tanyakan hasil uji perangkat keras kepada penulis.**
- **Posisi nol sendi 3 (Rev 8) pada robot asli belum diverifikasi.** Servo siku terpasang miring 45°,
  sehingga nol URDF mungkin tidak sama dengan nol servo.
- Gripper belum memiliki servo (mock).
- Ketelitian TCP pada robot asli (dibandingkan pengukuran fisik) belum diukur.

---

## 11. Antarmuka ROS (referensi)

| Topik / layanan | Tipe | Arah | Isi |
|---|---|---|---|
| `/kin/fk_query` | Float64MultiArray | GUI → node | q1..q6 (rad) |
| `/kin/fk_result` | Float64MultiArray | node → GUI | x y z roll pitch yaw tilt in_limits |
| `/kin/ik_query` | Float64MultiArray | GUI → node | x y z mode yaw_deg (mode 0/1/2) |
| `/kin/ik_solutions` | Float64MultiArray | node → GUI | 10 angka per solusi |
| `/kin/ik_duration_ms` | Float64 | node → | waktu hitung IK (ms) |
| `/kin/move_joints` | Float64MultiArray | GUI → node | q1..q6 (rad), gerakkan robot |
| `/kin/tcp_actual` | PoseStamped | node → GUI | TCP dari FK `/joint_states`, 10 Hz |
| `/kin/status` | String | node → GUI | laporan teks (log GUI) |
| `/kin/markers` | MarkerArray | node → RViz | bola TCP aktual/target |
| `/kin/fk_cmd`, `/kin/ik_goal` | Float64MultiArray (°), Point | terminal → node | perintah tanpa GUI |
| `/kinematics_tool/report` | std_srvs/Trigger | layanan | laporan posisi + verifikasi |
| `/arm_controller/follow_joint_trajectory` | FollowJointTrajectory | node → controller | trajectory sendi |
| `/joint_states` | JointState | master → semua | posisi sendi |
| `/sim/twin_follower/commands` | Float64MultiArray | twin_bridge → Gazebo | perintah posisi cermin |
| `/twin/status`, `/twin/sync_error` | String, JointState | twin_bridge → | status digital twin |

---

## 12. GUI (untuk deskripsi dan gambar)

Jendela berjudul "Uji Forward & Inverse Kinematics Manipulator Pro". Isinya dari atas ke bawah:
1. **Bar TCP aktual**: X, Y, Z (m) dan kemiringan gripper, diperbarui 10 Hz.
2. **Tab Forward Kinematics**:
   - 6 baris slider dan spinbox sudut (°), rentangnya diambil otomatis dari batas URDF, disertai label "aktual".
   - Tombol *Ambil dari robot*, *Semua nol*, dan *Kirim ke robot*.
   - Kotak hasil FK: X, Y, Z, Roll, Pitch, Yaw, dan "Miring sumbu gripper vs −Z", plus peringatan jika sudut di luar batas.
   - FK dihitung ulang setiap kali slider berubah.
3. **Tab Inverse Kinematics**:
   - Input X, Y, Z (m) dan pilihan orientasi (Posisi saja / Menghadap bawah, yaw bebas / Menghadap bawah + yaw).
   - Tombol *Hitung IK* dan *Isi dari posisi TCP sekarang*.
   - Tabel solusi beserta tombol *Kirim solusi terpilih ke robot* dan *Salin solusi terpilih ke tab FK*.
4. **Kotak Validasi**: target, aktual (FK dari encoder), selisih (mm), toleransi, dan hasil **SAMPAI** / **BELUM SAMPAI**.
5. **Log**: pesan dari `kinematics_tool`.
6. Peringatan merah jika ada lebih dari satu node `kinematics_tool` berjalan.

---

## 13. Cara menjalankan (ringkas)

```bash
source /opt/ros/humble/setup.bash && source ~/tugas_akhir/magang/install/setup.bash
ros2 launch manipulator_twin twin_bringup.launch.py mode:=sim      # atau hybrid / real
ros2 launch Manipulator_Pro_Gripper_Parent_description display.launch.py   # sumbu XYZ tiap frame di RViz
```
Argumen tambahan: `gui:=true|false`, `gazebo:=true|false`, `gazebo_gui:=true|false`, `rviz:=true|false`.
Rincian lengkap ada di `README.md`.

---

## 14. Saran kerangka bab (boleh disesuaikan penulis)

1. Pendahuluan: latar belakang, tujuan, batasan (Bagian 0 butir 4).
2. Dasar teori: transformasi homogen, URDF, FK, Jacobian geometrik, IK numerik DLS, ros2_control,
   Dynamixel Position Mode, konsep digital twin.
3. Perancangan sistem: arsitektur (Bagian 7–8), struktur paket (Bagian 3), tabel sendi (Bagian 4).
4. Implementasi: URDF + ros2_control, node kinematics_tool, GUI, digital twin.
5. Pengujian: unit test, contoh FK/IK (Bagian 9), uji digital twin mode sim. Uji perangkat keras **dari data penulis**.
6. Penutup.

Gambar yang disarankan (penulis yang mengambil):
- RViz dengan sumbu frame (`display.launch.py`).
- Tangkapan layar tab FK dan tab IK.
- Gazebo cermin berdampingan dengan robot asli.
- Diagram arsitektur (Bagian 7).
- Grafik rqt_graph node.
