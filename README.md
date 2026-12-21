# Magang: Manipulator Pro, Forward & Inverse Kinematics + Digital Twin (Position Control)

Workspace ROS 2 Humble ini berisi bagian Tugas Akhir yang khusus untuk:

1. **URDF robot** Manipulator Pro 6 DOF + gripper 2 jari (tanpa arena).
2. **Kontrol posisi (position mode)** untuk semua joint: lengan dan gripper.
3. **GUI** yang hanya punya tab **Forward Kinematics** dan **Inverse Kinematics**.
4. **Digital twin**: robot master (ros2_control) yang bisa tersambung ke servo **Dynamixel H54-100**,
   dicerminkan ke Gazebo.

> Penjelasan teknis lengkap untuk asisten AI penulis buku (Claude Desktop) ada di
> [KONTEKS_UNTUK_AI.md](KONTEKS_UNTUK_AI.md). Desain sistem mode full simulasi dan hybrid (diagram):
> [DESAIN_SISTEM.md](DESAIN_SISTEM.md).

## Isi `src/`

| Paket | Isi |
|---|---|
| `Manipulator_Pro_Gripper_Parent_description` | URDF/xacro robot, mesh STL, konfigurasi controller posisi, Gazebo cermin, RViz |
| `manipulator_kinematics` (C++) | Inti FK/IK (`chain_kinematics`), pembaca URDF, node `kinematics_tool`, unit test |
| `manipulator_twin` (Python) | GUI FK/IK (`twin_gui`), jembatan Gazebo (`twin_bridge`), launch file |
| `dynamixel_hardware_interface` | Driver ros2_control ROBOTIS untuk servo Dynamixel. **Salin manual**, lihat langkah 1. |

### File penting

```
Manipulator_Pro_Gripper_Parent_description/
  urdf/Manipulator_Pro_Gripper_Parent.xacro            robot (link, joint, batas sendi)
  urdf/Manipulator_Pro_Gripper_Parent.dynamixel.xacro  servo H54-100: Operating Mode 3 (Position), ID, port U2D2
  urdf/Manipulator_Pro_Gripper_Parent.hybrid_mock.xacro joint tanpa servo (mock, interface posisi)
  urdf/Manipulator_Pro_Gripper_Parent.ros2control      Gazebo cermin (interface posisi, namespace /sim)
  config/ros2_controllers_position.yaml                arm_controller + gripper_controller (position)
  config/ros2_controllers_mirror.yaml                  controller Gazebo cermin
manipulator_kinematics/
  src/chain_kinematics.cpp      FK (transformasi homogen dari URDF), Jacobian, IK numerik (DLS, multi-seed)
  src/kinematics_tool_node.cpp  node ROS: melayani GUI dan mengirim trajectory ke /arm_controller
  config/kinematics.yaml        parameter TCP, jumlah seed IK, kecepatan gerak, toleransi
manipulator_twin/
  manipulator_twin/gui/main_window.py   GUI tab FK dan IK
  manipulator_twin/twin_bridge.py       /joint_states master -> robot Gazebo /sim
  launch/twin_bringup.launch.py         satu perintah untuk semua mode
  launch/gui.launch.py                  GUI + kinematics_tool saja
```

## Arsitektur

```
           GUI (twin_gui)                        kinematics_tool (C++)
  tab FK: slider sudut  ──/kin/fk_query──▶   FK  ──/kin/fk_result──▶  tampil X Y Z R P Y
  tab IK: target X Y Z  ──/kin/ik_query──▶   IK  ──/kin/ik_solutions─▶ tabel solusi
  tombol "Kirim"        ──/kin/move_joints─▶ FollowJointTrajectory
                                                     │
                                                     ▼
                           MASTER ros2_control  /arm_controller, /gripper_controller (POSITION)
                           ├─ Dynamixel H54-100 (Goal Position, Operating Mode 3)   ◀─ mode hybrid / real
                           └─ mock_components (joint tanpa servo)
                                                     │ /joint_states
                                  ┌──────────────────┴───────────────────┐
                                  ▼                                      ▼
                     kinematics_tool: FK encoder               twin_bridge ──▶ Gazebo /sim (cermin)
                     ──/kin/tcp_actual──▶ GUI (validasi)
```

| Mode | Servo asli | Joint mock |
|---|---|---|
| `sim` | tidak ada | semua |
| `hybrid` | Rev 6, Rev 7 (ID 1, 2) | Rev 8, 9, 10, 19, gripper |
| `real` | Rev 6, 7, 8, 9, 10, 19 (ID 1–6) | gripper Rev 17/18 |

## 1. Persiapan (sekali saja)

```bash
# Driver Dynamixel ikut disalin dari workspace Tugas Akhir:
cp -r ~/tugas_akhir/ros2_ws/src/dynamixel_hardware_interface ~/tugas_akhir/magang/src/

# Izin port serial U2D2 (setelah ini logout lalu login lagi):
sudo usermod -aG dialout $USER

# (opsional) latensi USB U2D2 1 ms:
sudo cp ~/tugas_akhir/magang/src/Manipulator_Pro_Gripper_Parent_description/config/99-u2d2-latency.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## 2. Build

```bash
source /opt/ros/humble/setup.bash
cd ~/tugas_akhir/magang
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential
```

> **Catatan:** `~/.bashrc` saat ini juga men-source `~/tugas_akhir/ros2_ws/install/setup.bash`.
> Paket dengan nama yang sama (misalnya `Manipulator_Pro_Gripper_Parent_description`, `manipulator_twin`) ada di
> kedua workspace. Supaya versi magang yang dipakai, source workspace magang **paling akhir**, atau
> nonaktifkan baris `ros2_ws` di `~/.bashrc` saat mengerjakan magang.

Setiap terminal baru:

```bash
source /opt/ros/humble/setup.bash
source ~/tugas_akhir/magang/install/setup.bash
```

## 3. Menjalankan

**Full simulasi (tanpa servo):**
```bash
ros2 launch manipulator_twin twin_bringup.launch.py mode:=sim
```

**Hybrid (Rev 6/7 = servo H54-100 asli):** colokkan U2D2, nyalakan power servo, cek `ls /dev/serial/by-id/`
(namanya harus sama dengan `port_name` di `Manipulator_Pro_Gripper_Parent.dynamixel.xacro`), lalu:
```bash
ros2 launch manipulator_twin twin_bringup.launch.py mode:=hybrid
```

**Real (6 servo lengan):**
```bash
ros2 launch manipulator_twin twin_bringup.launch.py mode:=real
```

Argumen tambahan:

| Argumen | Default | Arti |
|---|---|---|
| `gui` | `true` | GUI FK/IK |
| `gazebo` | `true` | robot cermin di Gazebo |
| `gazebo_gui` | `true` | `false` = Gazebo tanpa jendela |
| `rviz` | `false` | `true` = tampilkan robot master di RViz |

### Melihat sumbu XYZ tiap frame (untuk gambar buku)

```bash
ros2 launch Manipulator_Pro_Gripper_Parent_description display.launch.py
```
RViz memakai `config/frames.rviz`: robot dibuat transparan, sumbu tiap frame ditampilkan
(**merah = X, hijau = Y, biru = Z**) lengkap dengan nama frame. Jendela *Joint State Publisher* ikut terbuka
supaya sudut joint bisa digeser sehingga frame yang bertumpuk terpisah. Frame tertentu bisa
dimatikan di *Displays → TF → Frames*. Untuk gambar URDF saja tanpa sumbu, hilangkan centang TF.

Frame joint = frame link anaknya (Revolute 6 → `base_link_upper_1`, Rev 7 → `arm_link_1_1`, Rev 8 → `arm_link_2_1`,
Rev 9 → `arm_link_3_1`, Rev 10 → `arm_link_4_1`, Rev 19 → `gripper_base_1`). Sumbu putar tiap joint ada di tag
`<axis>` URDF: Rev 6 = −Z, Rev 7/8/10 = +Y, Rev 9 = −Z, Rev 19 = +Z.

Sumbu frame juga bisa ditampilkan saat digital twin berjalan: `twin_bringup.launch.py ... rviz:=true`.

## 4. Memakai GUI

**Tab Forward Kinematics**
1. Geser slider atau isi sudut tiap joint (derajat). Hasil FK (posisi TCP X/Y/Z dan Roll/Pitch/Yaw) langsung dihitung.
2. **Kirim ke robot**: robot bergerak lewat `arm_controller` (position control).
3. **Ambil dari robot**: isi slider dengan sudut sekarang dari `/joint_states`.

**Tab Inverse Kinematics**
1. Isi target X, Y, Z (meter, frame `world`) dan pilih orientasi gripper
   (posisi saja / menghadap bawah / menghadap bawah + yaw).
2. **Hitung IK**: muncul tabel beberapa solusi (sudut tiap joint, galat posisi/orientasi, jarak dari pose sekarang).
3. Pilih satu baris, lalu **Kirim solusi terpilih ke robot**, atau **Salin ke tab FK** untuk diperiksa dulu.

**Kotak Validasi** di bawah membandingkan target dengan posisi TCP aktual (FK dari `/joint_states` = encoder
servo di mode hybrid/real) dan menampilkan **SAMPAI** atau **BELUM SAMPAI** sesuai toleransi (default 5 mm).

### Dari terminal (tanpa GUI)
```bash
ros2 topic pub --once /kin/fk_cmd std_msgs/msg/Float64MultiArray "{data: [0, 45, 70, 0, 65, 0]}"   # derajat
ros2 topic pub --once /kin/ik_goal geometry_msgs/msg/Point "{x: 0.30, y: 0.25, z: 0.12}"
ros2 service call /kinematics_tool/report std_srvs/srv/Trigger
ros2 topic echo /twin/status        # status digital twin (LIVE, latensi, selisih Gazebo)
```

## 5. Uji

```bash
colcon test --packages-select manipulator_kinematics && colcon test-result --verbose
```

## Keamanan saat memakai servo asli

- Coba `mode:=hybrid` dulu sebelum `mode:=real`.
- Mulai dari sudut kecil dan siapkan tangan di saklar power.
- Posisi nol joint 3 (Rev 8) di robot asli belum diverifikasi karena servo siku dipasang miring 45°.
- Kecepatan servo dibatasi `Profile Velocity` 2900 (29 rpm). Rev 6/7 juga diberi Min/Max Position Limit di
  `dynamixel.xacro`.
- Gripper Rev 17/18 belum punya servo, jadi selalu mock.
