# Desain Sistem: Mode Full Simulasi dan Mode Hybrid

Dokumen ini menjelaskan rancangan sistem kendali lengan **Manipulator Pro** pada dua mode operasi:

- **Full simulasi (`mode:=sim`)**: tidak ada servo. Semua sendi dihitung komputer (*mock*).
- **Hybrid (`mode:=hybrid`)**: sendi 1 dan 2 (Revolute 6, Revolute 7) memakai servo asli **Dynamixel H54-100**,
  sendi lainnya *mock*.

Kedua mode memakai **perangkat lunak di atas ros2_control yang sama persis**: GUI, `kinematics_tool`,
`arm_controller`, dan digital twin Gazebo. Bedanya **hanya** pada lapisan perangkat keras (*hardware interface*)
di dalam `ros2_control`. Inilah inti desainnya: pengujian di simulasi langsung berlaku untuk robot asli tanpa
mengubah kode.

Diagram ditulis dalam **Mermaid**. Diagram ini tampil langsung di VS Code, GitHub, dan Claude Desktop, dan bisa
diekspor ke PNG/SVG lewat <https://mermaid.live> untuk buku.

---

## 1. Lapisan sistem (sama untuk kedua mode)

```mermaid
flowchart TB
    subgraph L1["Lapisan 1: Antarmuka Pengguna"]
        GUI["twin_gui (Python/Qt)<br/>tab Forward Kinematics, tab Inverse Kinematics,<br/>kotak validasi, log"]
    end
    subgraph L2["Lapisan 2: Kinematika"]
        KIN["kinematics_tool (C++/Eigen)<br/>FK, Jacobian, IK DLS multi-seed,<br/>trajectory minimum-jerk, verifikasi"]
    end
    subgraph L3["Lapisan 3: Kontrol (ros2_control master, 100 Hz)"]
        CM["controller_manager"]
        AC["arm_controller<br/>JointTrajectoryController (position)"]
        GC["gripper_controller<br/>JointTrajectoryController (position)"]
        JSB["joint_state_broadcaster"]
    end
    subgraph L4["Lapisan 4: Hardware Interface (BERBEDA per mode)"]
        HW["sim: mock_components/GenericSystem (8 sendi)<br/>hybrid: DynamixelHardware (Rev 6, 7) + GenericSystem (6 sendi)"]
    end
    subgraph L5["Lapisan 5: Digital Twin"]
        TB["twin_bridge"] --> GZ["Gazebo /sim<br/>twin_follower (position, 1000 Hz)"]
    end
    GUI <--> KIN
    KIN -- "FollowJointTrajectory" --> AC
    AC & GC --> CM --> HW
    HW --> JSB
    JSB -- "/joint_states" --> KIN
    JSB -- "/joint_states" --> TB
```

| Lapisan | Komponen | Paket | Mode sim | Mode hybrid |
|---|---|---|---|---|
| 1 | `twin_gui` | `manipulator_twin` | sama | sama |
| 2 | `kinematics_tool` | `manipulator_kinematics` | sama | sama |
| 3 | `controller_manager`, `arm_controller`, `gripper_controller`, `joint_state_broadcaster` | ROS 2 `ros2_control` | sama | sama |
| 4 | *hardware interface* | `mock_components`, `dynamixel_hardware_interface` | 1 sistem mock | 1 sistem Dynamixel + 1 sistem mock |
| 5 | `twin_bridge`, Gazebo | `manipulator_twin`, `ros_gz_sim` | sama | sama |

---

## 2. Mode Full Simulasi (`mode:=sim`)

### 2.1 Tujuan

- Menguji URDF, FK, IK, GUI, dan alur kontrol posisi **tanpa risiko** dan tanpa perangkat keras.
- Memeriksa jangkauan, batas sendi, dan solusi IK sebelum mencoba robot asli.

### 2.2 Diagram blok

```mermaid
flowchart LR
    U(["Pengguna"]) --> GUI["twin_gui"]
    GUI -- "/kin/fk_query<br/>/kin/ik_query<br/>/kin/move_joints" --> KIN["kinematics_tool"]
    KIN -- "/kin/fk_result<br/>/kin/ik_solutions<br/>/kin/tcp_actual<br/>/kin/status" --> GUI
    KIN -- "action<br/>/arm_controller/follow_joint_trajectory" --> AC["arm_controller"]

    subgraph MASTER["MASTER: ros2_control_node (100 Hz)"]
        AC --> MOCK["HybridMockSystem<br/>mock_components/GenericSystem<br/>Rev 6, 7, 8, 9, 10, 19, 17, 18<br/>state = command (posisi)"]
        GC["gripper_controller"] --> MOCK
        MOCK --> JSB["joint_state_broadcaster"]
    end

    JSB -- "/joint_states" --> KIN
    JSB -- "/joint_states" --> RSP["robot_state_publisher<br/>/tf"]
    JSB -- "/joint_states" --> TB["twin_bridge"]
    TB -- "/sim/twin_follower/commands" --> GZ["Gazebo (namespace /sim)<br/>robot saja, tanpa arena"]
    GZ -- "/sim/joint_states" --> TB
    TB -- "/twin/status<br/>/twin/sync_error" --> OUT(["pemantauan"])
```

### 2.3 Susunan ros2_control (hasil xacro `hardware_joint_count:=0`)

| Sistem ros2_control | Plugin | Sendi | Command interface | State interface |
|---|---|---|---|---|
| `HybridMockSystem` | `mock_components/GenericSystem` | Rev 6, 7, 8, 9, 10, 19, 17, 18 | position | position (awal 0), velocity |

- `calculate_dynamics = false`, sehingga posisi *state* langsung sama dengan perintah posisi pada siklus yang sama.
  Model ini ideal, tanpa keterlambatan dan tanpa galat aktuator.
- Konsekuensinya, pada mode ini galat pelacakan sendi bernilai ≈ 0. Galat yang tersisa hanya galat numerik IK
  (orde 0,1 mm).

### 2.4 Daftar node

| Node | Fungsi | Laju |
|---|---|---|
| `robot_state_publisher` | URDF master → `/robot_description`, `/joint_states` → `/tf` | per pesan |
| `controller_manager` (`ros2_control_node`) | siklus read → update → write | 100 Hz |
| `joint_state_broadcaster` | menerbitkan `/joint_states` | 100 Hz |
| `arm_controller` | interpolasi trajectory 6 sendi lengan → perintah posisi | 100 Hz |
| `gripper_controller` | trajectory 2 jari | 100 Hz |
| `kinematics_tool` | FK/IK, trajectory, verifikasi, `/kin/tcp_actual` | 10 Hz (live) |
| `twin_gui` | GUI, timer tampilan | 25 Hz (40 ms) |
| `twin_bridge` | meneruskan `/joint_states` → Gazebo, status twin | per pesan, status 1 Hz |
| `/sim/robot_state_publisher` | URDF Gazebo (`/sim/robot_description`), TF ke `/sim/tf` | per pesan |
| `/sim/controller_manager` (`gz_ros2_control`) | `twin_follower` + `joint_state_broadcaster` Gazebo | 1000 Hz |
| `clock_bridge` | `/clock` Gazebo → ROS | – |

### 2.5 Perintah

```bash
ros2 launch manipulator_twin twin_bringup.launch.py mode:=sim
# lebih ringan: gazebo_gui:=false  atau  gazebo:=false
```

---

## 3. Mode Hybrid (`mode:=hybrid`)

### 3.1 Tujuan

- Menyambungkan **digital twin ke perangkat keras nyata** secara bertahap. Hanya 2 sendi pangkal yang memakai servo
  asli, sehingga risiko kecil dan sendi lain tetap bisa dipakai untuk menguji FK/IK penuh.
- Menunjukkan bahwa perintah yang sama dari GUI dijalankan oleh servo H54-100, lalu posisi encoder servo kembali ke
  GUI (validasi) dan ke Gazebo (cermin).

### 3.2 Diagram perangkat keras

```mermaid
flowchart LR
    PC["PC Ubuntu 22.04<br/>ROS 2 Humble"] -- "USB<br/>(FTDI, latency timer 1 ms)" --> U2D2["U2D2<br/>USB ↔ RS-485"]
    U2D2 -- "RS-485, 1 Mbps<br/>Protokol Dynamixel 2.0" --> S1["H54-100<br/>ID 1 = Revolute 6<br/>(sendi 1, pangkal)"]
    S1 -- "rantai daisy-chain" --> S2["H54-100<br/>ID 2 = Revolute 7<br/>(sendi 2, bahu)"]
    PSU["Catu daya servo<br/>(sesuai spesifikasi H54, 24 V)"] --> S1
    PSU --> S2
```

> Catatan untuk penulis: detail kabel (hub daya, urutan daisy-chain, catu daya yang dipakai) **sesuaikan dengan
> rangkaian sebenarnya** di lab. Diagram ini hanya menggambarkan hubungan logis.

Parameter komunikasi dan servo (dari `Manipulator_Pro_Gripper_Parent.dynamixel.xacro`):

| Parameter | Nilai |
|---|---|
| Port | `/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTBIHSYZ-if00-port0` |
| Baud rate | 1.000.000 bps |
| `use_fast_read_protocol` | false |
| `error_timeout_ms` | 500 |
| `disable_torque_at_init` | true |
| Operating Mode | 3 (Position Control) |
| Profile Velocity | 2900 × 0,01 rpm = 29 rpm (≈ 3,04 rad/s) |
| Return Delay Time | 0 |
| Batas posisi Rev 6 (ID 1) | ±493.557 raw ≈ ±177° (URDF ±175°) |
| Batas posisi Rev 7 (ID 2) | ±256.539 raw ≈ ±92° (URDF ±90°) |
| Resolusi | 1.003.846 langkah / putaran |

### 3.3 Diagram blok perangkat lunak

```mermaid
flowchart LR
    U(["Pengguna"]) --> GUI["twin_gui"]
    GUI -- "/kin/*" --> KIN["kinematics_tool"]
    KIN -- "/kin/fk_result, /kin/ik_solutions,<br/>/kin/tcp_actual (FK dari encoder)" --> GUI
    KIN -- "FollowJointTrajectory" --> AC["arm_controller"]

    subgraph MASTER["MASTER: ros2_control_node (100 Hz)"]
        AC -- "position Rev 6, 7" --> DXL["DynamixelHardwareSystem<br/>dynamixel_hardware_interface<br/>Rev 6 (ID 1), Rev 7 (ID 2)"]
        AC -- "position Rev 8, 9, 10, 19" --> MOCK["HybridMockSystem<br/>mock_components/GenericSystem<br/>Rev 8, 9, 10, 19, 17, 18"]
        GC["gripper_controller"] -- "position Rev 17, 18" --> MOCK
        DXL --> JSB["joint_state_broadcaster"]
        MOCK --> JSB
    end

    DXL <-- "Goal Position (tulis) / Present Position, Velocity, Current (baca)<br/>U2D2, RS-485" --> SERVO[["Servo H54-100<br/>ID 1, ID 2<br/>PID posisi internal"]]

    JSB -- "/joint_states<br/>(Rev 6, 7 = encoder asli)" --> KIN
    JSB -- "/joint_states" --> TB["twin_bridge"] -- "/sim/twin_follower/commands" --> GZ["Gazebo /sim"]
    JSB -- "/joint_states" --> RSP["robot_state_publisher"]
```

### 3.4 Susunan ros2_control (hasil xacro `hardware_joint_count:=2`)

| Sistem ros2_control | Plugin | Sendi | Command interface | State interface |
|---|---|---|---|---|
| `DynamixelHardwareSystem` | `dynamixel_hardware_interface/DynamixelHardware` | Rev 6, Rev 7 | position → *Goal Position* | position, velocity, effort ← *Present Position / Velocity / Current* |
| `HybridMockSystem` | `mock_components/GenericSystem` | Rev 8, 9, 10, 19, 17, 18 | position | position (awal 0), velocity |

`controller_manager` menggabungkan kedua sistem. Bagi `arm_controller`, keenam sendi terlihat sama: semuanya
punya interface `position`. Controller **tidak tahu** sendi mana yang asli dan mana yang mock.

### 3.5 Perbedaan perilaku dibanding mode sim

| Aspek | Sim | Hybrid |
|---|---|---|
| Posisi Rev 6/7 di `/joint_states` | sama dengan perintah (ideal) | **encoder servo asli** (ada keterlambatan dan galat PID) |
| Validasi GUI "Aktual (FK dari encoder)" | ideal | memuat galat nyata sendi 1–2 |
| Batas kecepatan | dari trajectory saja (0,5 rad/s, min 2 s) | trajectory + Profile Velocity servo (29 rpm) |
| Pengaman batas sudut | batas URDF (ditolak `kinematics_tool`) | batas URDF + Min/Max Position Limit di servo |
| Toleransi `arm_controller` | – | lintasan 0,2 rad (Rev 6/7), goal 0,03 rad, `goal_time` 5 s |
| Gangguan komunikasi | tidak ada | error baca/tulis > 500 ms dilaporkan driver |
| Gazebo | cermin pose ideal | cermin pose dengan Rev 6/7 dari servo |

### 3.6 Urutan saat mulai (startup)

```mermaid
sequenceDiagram
    participant L as twin_bringup
    participant CM as controller_manager
    participant D as DynamixelHardware
    participant S as Servo H54 (ID 1, 2)
    participant M as GenericSystem (mock)
    participant AC as arm_controller
    L->>CM: jalankan dengan URDF master (hardware_joint_count=2)
    CM->>D: on_init / on_configure
    D->>S: buka port U2D2, ping ID 1 dan 2
    D->>S: torsi OFF (disable_torque_at_init), tulis Operating Mode 3,<br/>Profile Velocity, Min/Max Position Limit
    CM->>M: on_init (Rev 8, 9, 10, 19, 17, 18 = 0 rad)
    CM->>D: on_activate (torsi servo diaktifkan oleh driver)
    L->>CM: spawner: joint_state_broadcaster, arm_controller, gripper_controller
    CM->>AC: activate. Perintah awal = posisi sekarang (robot diam di tempat)
    D->>CM: setiap siklus 10 ms: baca Present Position, tulis Goal Position
```

> Detail persis langkah inisialisasi di dalam driver (urutan tulis register) mengikuti implementasi
> `dynamixel_hardware_interface` dari ROBOTIS. Tabel di atas meringkas parameter yang **dikonfigurasi** di xacro.

### 3.7 Perintah

```bash
# sekali: izin port serial (logout/login setelahnya)
sudo usermod -aG dialout $USER
# colokkan U2D2, nyalakan catu daya servo, pastikan port terlihat
ls /dev/serial/by-id/
ros2 launch manipulator_twin twin_bringup.launch.py mode:=hybrid
ros2 topic echo /twin/status        # harus LIVE
```

---

## 4. Alur satu perintah (berlaku di kedua mode)

Contoh: pengguna menghitung IK lalu mengirim solusi ke robot.

```mermaid
sequenceDiagram
    actor P as Pengguna
    participant G as twin_gui
    participant K as kinematics_tool
    participant A as arm_controller
    participant H as Hardware (mock / H54)
    participant J as joint_state_broadcaster
    participant T as twin_bridge → Gazebo

    P->>G: isi X, Y, Z dan mode orientasi, klik "Hitung IK"
    G->>K: /kin/ik_query [x y z mode yaw]
    K->>K: inverseAll: DLS multi-seed (≤ 16 solusi, urut terdekat)
    K-->>G: /kin/ik_solutions (tabel)
    P->>G: pilih baris, klik "Kirim solusi terpilih ke robot"
    G->>K: /kin/move_joints [q1..q6]
    K->>K: cek batas sendi, durasi = max(2 s, Δq_maks / 0,5 rad/s),<br/>trajectory minimum-jerk tiap 0,1 s
    K->>A: FollowJointTrajectory (goal)
    loop setiap 10 ms (100 Hz)
        A->>H: perintah posisi tiap sendi
        H-->>J: posisi aktual (mock = perintah, H54 = encoder)
        J-->>K: /joint_states
        J-->>T: /joint_states → /sim/twin_follower/commands
    end
    A-->>K: hasil action (SUCCESSFUL / gagal toleransi)
    K->>K: tunggu settle_time 1 s, FK dari /joint_states,<br/>galat posisi & orientasi, silang-cek FK vs TF
    K-->>G: /kin/status (laporan), /kin/tcp_actual
    G-->>P: kotak validasi: SAMPAI / BELUM SAMPAI (toleransi 5 mm)
```

---

## 5. Pemilihan mode di kode

Satu argumen launch (`mode`) mengubah **satu** argumen xacro (`hardware_joint_count`). Argumen itu menentukan
sendi mana yang dimasukkan ke sistem Dynamixel dan mana yang ke sistem mock.

```
twin_bringup.launch.py      HW_COUNT = {'sim': '0', 'hybrid': '2', 'real': '6'}
        │  xacro: use_hardware=true, use_hybrid_mock=true, hardware_joint_count=HW_COUNT[mode]
        ▼
Manipulator_Pro_Gripper_Parent.xacro
        ├── .dynamixel.xacro    dibuat jika hardware_joint_count ≥ 1;
        │                       sendi ke-n masuk jika hardware_joint_count ≥ n (Rev 6 & 7 berpasangan pada ≥ 2)
        └── .hybrid_mock.xacro  sendi lengan yang TIDAK dipegang servo + gripper Rev 17/18 (selalu)
```

Mode `real` (`hardware_joint_count=6`) memakai mekanisme yang sama dengan 6 servo (ID 1–6). Mode ini di luar
cakupan dokumen ini dan belum diuji.

---

## 6. Digital twin: master dan cermin

| | Master | Cermin (Gazebo) |
|---|---|---|
| URDF | `Manipulator_Pro_Gripper_Parent.xacro` + ros2_control mock/Dynamixel | `Manipulator_Pro_Gripper_Parent.xacro use_gazebo:=true` (ros2_control `gz_ros2_control`) |
| Namespace | global (`/joint_states`, `/tf`) | `/sim` (`/sim/joint_states`, `/sim/tf`) |
| Jam | jam dinding (`use_sim_time: false`) | jam simulasi Gazebo |
| Controller | `arm_controller`, `gripper_controller` (trajectory) | `twin_follower` (`JointGroupPositionController`), tanpa action |
| Laju | 100 Hz | 1000 Hz |
| Peran | **satu-satunya** yang memerintah robot | hanya mengikuti, tidak bisa diperintah dari GUI |

Status `twin_bridge` (`/twin/status`):

```mermaid
stateDiagram-v2
    [*] --> MENUNGGU_MASTER
    MENUNGGU_MASTER --> SINKRONISASI: pesan /joint_states pertama (semua 8 sendi)
    SINKRONISASI --> LIVE: transisi halus 2 s (smoothstep) selesai
    LIVE --> MASTER_HILANG: tidak ada /joint_states > 0,5 s
    MASTER_HILANG --> SINKRONISASI: master kembali
```

Contoh keluaran pada mode sim (terukur 21 Desember 2026):
`LIVE | master 100 Hz, latensi rata2 0,41 ms maks 0,84 ms | selisih Gazebo lengan maks 0,00 deg | gripper bebas`

---

## 7. Ringkasan perbandingan

| | Full simulasi | Hybrid |
|---|---|---|
| Argumen | `mode:=sim` | `mode:=hybrid` |
| `hardware_joint_count` | 0 | 2 |
| Servo asli | – | H54-100 ID 1 (Rev 6), ID 2 (Rev 7) |
| Sendi mock | 6 lengan + 2 jari | 4 lengan (Rev 8, 9, 10, 19) + 2 jari |
| Perangkat keras | hanya PC | PC + U2D2 + 2 servo H54-100 + catu daya |
| Kontrol | position (semua sendi) | position (semua sendi), servo Operating Mode 3 |
| GUI / kinematika / controller | sama | sama |
| Status pengujian | **terverifikasi** di folder magang | belum diuji ulang dari folder magang (data uji dari penulis) |
