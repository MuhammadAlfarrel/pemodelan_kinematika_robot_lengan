"""Jendela utama GUI Manipulator Pro: tab Forward Kinematics dan Inverse Kinematics.

Berbicara dengan node C++ `kinematics_tool` (paket manipulator_kinematics) lewat topic /kin/*.
Tidak ada perhitungan kinematika di sini: GUI hanya mengirim permintaan dan menampilkan hasil.

    /kin/fk_query    [q1..q6] rad              -> /kin/fk_result  [x y z roll pitch yaw tilt in_limits]
    /kin/ik_query    [x y z mode yaw_deg]      -> /kin/ik_solutions (10 angka per solusi)
    /kin/move_joints [q1..q6] rad              -> robot bergerak lewat /arm_controller (position control)
    /kin/tcp_actual  PoseStamped               <- FK dari encoder / joint_states (posisi TCP sebenarnya)

Jalankan lewat:  ros2 launch manipulator_twin twin_bringup.launch.py mode:=sim gui:=true
           atau: ros2 launch manipulator_twin gui.launch.py
"""
import math
import sys
import threading
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from python_qt_binding.QtCore import Qt, QTimer
from python_qt_binding.QtWidgets import (
    QAbstractItemView, QApplication, QButtonGroup, QDoubleSpinBox, QGridLayout,
    QGroupBox, QHBoxLayout, QHeaderView, QLabel, QPlainTextEdit, QPushButton,
    QRadioButton, QSlider, QTableWidget, QTableWidgetItem, QTabWidget,
    QVBoxLayout, QWidget)

JOINTS = ['Revolute 6', 'Revolute 7', 'Revolute 8', 'Revolute 9', 'Revolute 10', 'Revolute 19']
IK_COLS = 10  # q1..q6 (rad), galat posisi mm, galat orientasi deg, yaw deg, jarak deg


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class GuiNode(Node):
    """Node ROS GUI: menyimpan data terbaru dari kinematics_tool; dibaca oleh timer Qt."""

    def __init__(self):
        super().__init__('twin_gui')
        self.limits_deg = {j: (-180.0, 180.0) for j in JOINTS}
        self.limits_loaded = False
        self.joint_deg = {}
        self.tcp = None            # (x, y, z, tilt_deg)
        self.fk_result = None      # [x y z roll pitch yaw tilt in_limits]
        self.ik_rows = None        # list of 10 angka per solusi
        self.messages = []

        self.pub_fk = self.create_publisher(Float64MultiArray, '/kin/fk_query', 10)
        self.pub_ik = self.create_publisher(Float64MultiArray, '/kin/ik_query', 10)
        self.pub_move = self.create_publisher(Float64MultiArray, '/kin/move_joints', 10)
        self.create_subscription(Float64MultiArray, '/kin/fk_result', self._on_fk, 10)
        self.create_subscription(Float64MultiArray, '/kin/ik_solutions', self._on_ik, 10)
        self.create_subscription(PoseStamped, '/kin/tcp_actual', self._on_tcp, 10)
        self.create_subscription(String, '/kin/status', self._on_status, 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/robot_description', self._on_urdf, latched)

    # ---- callback
    def _on_urdf(self, msg):
        """Batas sendi slider diambil dari URDF."""
        try:
            root = ET.fromstring(msg.data)
            for joint in root.iter('joint'):
                name = joint.get('name')
                limit = joint.find('limit')
                if name in self.limits_deg and limit is not None:
                    lo = float(limit.get('lower', -math.pi))
                    hi = float(limit.get('upper', math.pi))
                    self.limits_deg[name] = (math.degrees(lo), math.degrees(hi))
            self.limits_loaded = True
        except ET.ParseError:
            pass

    def _on_fk(self, msg):
        self.fk_result = list(msg.data)

    def _on_ik(self, msg):
        data = list(msg.data)
        self.ik_rows = [data[i:i + IK_COLS] for i in range(0, len(data) - IK_COLS + 1, IK_COLS)]

    def _on_tcp(self, msg):
        o = msg.pose.orientation
        r22 = 1.0 - 2.0 * (o.x * o.x + o.y * o.y)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -r22))))
        p = msg.pose.position
        self.tcp = (p.x, p.y, p.z, tilt)

    def _on_status(self, msg):
        self.messages.append(msg.data)

    def _on_js(self, msg):
        for n, p in zip(msg.name, msg.position):
            if n in JOINTS:
                self.joint_deg[n] = math.degrees(p)

    # ---- kirim
    def send(self, pub, values):
        m = Float64MultiArray()
        m.data = [float(v) for v in values]
        pub.publish(m)


class MainWindow(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.setWindowTitle('Uji Forward & Inverse Kinematics Manipulator Pro')
        self.resize(1000, 780)
        self.target_xyz = None     # (x, y, z) target terakhir yang dikirim, untuk validasi
        self.fk_dirty = True
        self.ik_solution_q = []
        self._limits_applied = False

        root = QVBoxLayout(self)
        self.live_label = QLabel('Menunggu node kinematika ...')
        self.live_label.setStyleSheet('font-size: 15px; font-weight: bold;')
        root.addWidget(self.live_label)
        self.dup_label = QLabel('')
        self.dup_label.setStyleSheet('color: white; background: #c0392b; font-weight: bold; padding: 4px;')
        self.dup_label.setVisible(False)
        root.addWidget(self.dup_label)
        self._dup_ticks = 0

        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_fk_tab(), 'Forward Kinematics')
        self.tabs.addTab(self._build_ik_tab(), 'Inverse Kinematics')
        root.addWidget(self.tabs, 5)
        root.addWidget(self._build_validation_box())

        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setMaximumHeight(130)
        root.addWidget(self.log, 1)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(40)

    # ================= tab FK =================
    def _build_fk_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        grid = QGridLayout()
        self.sliders, self.spins, self.actual_labels = {}, {}, {}
        for row, name in enumerate(JOINTS):
            lo, hi = self.node.limits_deg[name]
            grid.addWidget(QLabel(name), row, 0)
            s = QSlider(Qt.Horizontal)
            s.setRange(int(lo * 10), int(hi * 10))
            sp = QDoubleSpinBox()
            sp.setRange(lo, hi)
            sp.setDecimals(1)
            sp.setSingleStep(0.5)
            sp.setSuffix(' °')
            act = QLabel('aktual: -')
            act.setMinimumWidth(120)
            s.valueChanged.connect(lambda v, n=name: self._slider_moved(n, v))
            sp.valueChanged.connect(lambda v, n=name: self._spin_changed(n, v))
            grid.addWidget(s, row, 1)
            grid.addWidget(sp, row, 2)
            grid.addWidget(act, row, 3)
            grid.setColumnStretch(1, 1)
            self.sliders[name], self.spins[name], self.actual_labels[name] = s, sp, act
        lay.addLayout(grid)

        btns = QHBoxLayout()
        b_pull = QPushButton('Ambil dari robot')
        b_zero = QPushButton('Semua nol')
        b_send = QPushButton('Kirim ke robot')
        b_send.setStyleSheet('font-weight: bold;')
        b_pull.clicked.connect(self.pull_from_robot)
        b_zero.clicked.connect(lambda: self.set_fk_values([0.0] * 6))
        b_send.clicked.connect(self.send_fk)
        for b in (b_pull, b_zero, b_send):
            btns.addWidget(b)
        lay.addLayout(btns)

        box = QGroupBox('Hasil FK: posisi end effector (TCP, 1.5 cm dari ujung gripper)')
        g = QGridLayout(box)
        self.fk_labels = {}
        for i, key in enumerate(['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw', 'Miring sumbu gripper vs -Z']):
            g.addWidget(QLabel(key), i // 4, (i % 4) * 2)
            lab = QLabel('-')
            lab.setStyleSheet('font-weight: bold;')
            g.addWidget(lab, i // 4, (i % 4) * 2 + 1)
            self.fk_labels[key] = lab
        self.fk_warning = QLabel('')
        self.fk_warning.setStyleSheet('color: #c0392b; font-weight: bold;')
        g.addWidget(self.fk_warning, 2, 0, 1, 8)
        lay.addWidget(box)
        lay.addStretch(1)
        return w

    def _slider_moved(self, name, v):
        sp = self.spins[name]
        sp.blockSignals(True)
        sp.setValue(v / 10.0)
        sp.blockSignals(False)
        self.fk_dirty = True

    def _spin_changed(self, name, v):
        s = self.sliders[name]
        s.blockSignals(True)
        s.setValue(int(round(v * 10)))
        s.blockSignals(False)
        self.fk_dirty = True

    def fk_values_deg(self):
        return [self.spins[n].value() for n in JOINTS]

    def set_fk_values(self, values_deg):
        for n, v in zip(JOINTS, values_deg):
            self.spins[n].setValue(v)
        self.fk_dirty = True

    def pull_from_robot(self):
        if all(n in self.node.joint_deg for n in JOINTS):
            self.set_fk_values([self.node.joint_deg[n] for n in JOINTS])
        else:
            self.log.appendPlainText('Belum ada /joint_states.')

    def send_fk(self):
        if self.node.fk_result is not None:
            self.target_xyz = tuple(self.node.fk_result[:3])
        self.node.send(self.node.pub_move, [math.radians(v) for v in self.fk_values_deg()])

    # ================= tab IK =================
    def _build_ik_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)

        inp = QGridLayout()
        self.ik_spins = {}
        for col, (key, default) in enumerate([('X', 0.20), ('Y', 0.30), ('Z', 0.10)]):
            inp.addWidget(QLabel(key + ' (m)'), 0, col * 2)
            sp = QDoubleSpinBox()
            sp.setRange(-2.0, 2.0)
            sp.setDecimals(3)
            sp.setSingleStep(0.005)
            sp.setValue(default)
            inp.addWidget(sp, 0, col * 2 + 1)
            self.ik_spins[key] = sp
        lay.addLayout(inp)

        mode_box = QGroupBox('Orientasi gripper')
        mb = QHBoxLayout(mode_box)
        self.mode_group = QButtonGroup(self)
        self.rb_pos = QRadioButton('Posisi saja')
        self.rb_down = QRadioButton('Menghadap bawah, yaw bebas')
        self.rb_yaw = QRadioButton('Menghadap bawah + yaw:')
        self.rb_down.setChecked(True)
        for i, rb in enumerate((self.rb_pos, self.rb_down, self.rb_yaw)):
            self.mode_group.addButton(rb, i)
            mb.addWidget(rb)
        self.yaw_spin = QDoubleSpinBox()
        self.yaw_spin.setRange(-180.0, 180.0)
        self.yaw_spin.setSuffix(' °')
        self.yaw_spin.setDecimals(1)
        mb.addWidget(self.yaw_spin)
        mb.addStretch(1)
        lay.addWidget(mode_box)

        row = QHBoxLayout()
        b_calc = QPushButton('Hitung IK')
        b_calc.setStyleSheet('font-weight: bold;')
        b_fill = QPushButton('Isi dari posisi TCP sekarang')
        b_calc.clicked.connect(self.compute_ik)
        b_fill.clicked.connect(self.fill_from_tcp)
        row.addWidget(b_calc)
        row.addWidget(b_fill)
        row.addStretch(1)
        lay.addLayout(row)

        self.ik_note = QLabel('')
        lay.addWidget(self.ik_note)

        heads = ['No'] + ['R6', 'R7', 'R8', 'R9', 'R10', 'R19'] + [
            'Δpos mm', 'Δori °', 'Yaw °', 'Jarak °', 'Catatan']
        self.table = QTableWidget(0, len(heads))
        self.table.setHorizontalHeaderLabels(heads)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        self.table.setMinimumHeight(240)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        lay.addWidget(self.table, 1)
        lay.addWidget(QLabel('Δpos/Δori = galat solusi terhadap target. Jarak = selisih sendi terbesar dari pose robot sekarang.'))

        row2 = QHBoxLayout()
        b_send = QPushButton('Kirim solusi terpilih ke robot')
        b_send.setStyleSheet('font-weight: bold;')
        b_copy = QPushButton('Salin solusi terpilih ke tab FK')
        b_send.clicked.connect(self.send_selected_solution)
        b_copy.clicked.connect(self.copy_selected_to_fk)
        row2.addWidget(b_send)
        row2.addWidget(b_copy)
        row2.addStretch(1)
        lay.addLayout(row2)
        return w

    def ik_xyz(self):
        return [self.ik_spins[k].value() for k in ('X', 'Y', 'Z')]

    def compute_ik(self):
        mode = self.mode_group.checkedId()
        self.node.ik_rows = None
        self.ik_note.setText('Menghitung ...')
        self.node.send(self.node.pub_ik, self.ik_xyz() + [mode, self.yaw_spin.value()])

    def fill_from_tcp(self):
        if self.node.tcp is None:
            return
        for k, v in zip(('X', 'Y', 'Z'), self.node.tcp[:3]):
            self.ik_spins[k].setValue(round(v, 3))

    def _note_for(self, q_deg, target):
        notes = []
        if abs(q_deg[3]) > 90.0:
            notes.append('pergelangan terbalik')
        az = math.degrees(math.atan2(target[1], target[0]))
        if abs(wrap_deg(az - (-q_deg[0]))) > 90.0:
            notes.append('lengan menghadap belakang')
        return ', '.join(notes) if notes else 'normal'

    def fill_table(self, rows):
        target = self.ik_xyz()
        self.table.setRowCount(len(rows))
        self.ik_solution_q = []
        for r, d in enumerate(rows):
            q_deg = [math.degrees(v) for v in d[:6]]
            self.ik_solution_q.append(d[:6])
            cells = ['%d' % (r + 1)] + ['%.1f' % v for v in q_deg] + [
                '%.2f' % d[6], '%.2f' % d[7], '%.0f' % d[8], '%.0f' % d[9],
                self._note_for(q_deg, target)]
            for c, text in enumerate(cells):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignCenter)
                self.table.setItem(r, c, item)
        if rows:
            self.table.selectRow(0)

    def selected_solution(self):
        r = self.table.currentRow()
        if r < 0 or r >= len(self.ik_solution_q):
            return None
        return self.ik_solution_q[r]

    def send_selected_solution(self):
        q = self.selected_solution()
        if q is None:
            self.log.appendPlainText('Pilih satu baris solusi dulu.')
            return
        self.target_xyz = tuple(self.ik_xyz())
        self.node.send(self.node.pub_move, q)

    def copy_selected_to_fk(self):
        q = self.selected_solution()
        if q is None:
            return
        self.set_fk_values([math.degrees(v) for v in q])
        self.tabs.setCurrentIndex(0)

    # ================= validasi =================
    def _build_validation_box(self):
        box = QGroupBox('Validasi: apakah robot sudah di titik yang diinginkan?')
        g = QGridLayout(box)
        self.val_target = QLabel('Target: -')
        self.val_actual = QLabel('Aktual (FK dari encoder): -')
        self.val_error = QLabel('Selisih: -')
        self.val_error.setStyleSheet('font-size: 15px; font-weight: bold;')
        g.addWidget(self.val_target, 0, 0)
        g.addWidget(self.val_actual, 0, 1)
        g.addWidget(self.val_error, 1, 0)
        g.addWidget(QLabel('Toleransi:'), 1, 1, Qt.AlignRight)
        self.tol = QDoubleSpinBox()
        self.tol.setRange(0.1, 50.0)
        self.tol.setValue(5.0)
        self.tol.setSuffix(' mm')
        g.addWidget(self.tol, 1, 2)
        self.val_verdict = QLabel('-')
        self.val_verdict.setStyleSheet('font-size: 18px; font-weight: bold;')
        g.addWidget(self.val_verdict, 0, 2)
        return box

    # ================= loop =================
    def tick(self):
        if self.node.limits_loaded and not self._limits_applied:
            for n in JOINTS:
                lo, hi = self.node.limits_deg[n]
                self.sliders[n].setRange(int(lo * 10), int(hi * 10))
                self.spins[n].setRange(lo, hi)
            self._limits_applied = True

        if self.fk_dirty:
            self.fk_dirty = False
            self.node.send(self.node.pub_fk, [math.radians(v) for v in self.fk_values_deg()])

        for n in JOINTS:
            if n in self.node.joint_deg:
                self.actual_labels[n].setText('aktual: %.1f°' % self.node.joint_deg[n])

        fk = self.node.fk_result
        if fk is not None and len(fk) >= 8:
            for key, v, unit in (('X', fk[0], ' m'), ('Y', fk[1], ' m'), ('Z', fk[2], ' m'),
                                 ('Roll', fk[3], '°'), ('Pitch', fk[4], '°'), ('Yaw', fk[5], '°'),
                                 ('Miring sumbu gripper vs -Z', fk[6], '°')):
                fmt = '%.4f' if unit == ' m' else '%.1f'
                self.fk_labels[key].setText((fmt % v) + unit)
            self.fk_warning.setText('' if fk[7] > 0.5 else
                                    'Sudut di luar batas sendi, robot akan menolak perintah ini.')

        if self.node.ik_rows is not None:
            rows = self.node.ik_rows
            self.node.ik_rows = None
            self.fill_table(rows)
            self.ik_note.setText('%d solusi ditemukan.' % len(rows) if rows else
                                 'TIDAK ADA solusi: titik di luar jangkauan atau batas sendi.')

        while self.node.messages:
            self.log.appendPlainText(self.node.messages.pop(0))

        self._dup_ticks += 1
        if self._dup_ticks >= 25:  # ~1 detik
            self._dup_ticks = 0
            n_pub = self.node.count_publishers('/kin/tcp_actual')
            if n_pub > 1:
                self.dup_label.setText(
                    'PERINGATAN: %d node kinematics_tool berjalan sekaligus. Hentikan yang lain '
                    '(hasil validasi akan berkedip-kedip dan perintah terkirim ganda).' % n_pub)
            self.dup_label.setVisible(n_pub > 1)

        tcp = self.node.tcp
        if tcp is None:
            self.live_label.setText('Menunggu node kinematika ...')
        else:
            self.live_label.setText('TCP aktual:  X = %.4f   Y = %.4f   Z = %.4f  m     (miring %.1f°)' % tcp)
            self._update_validation(tcp)

    def _update_validation(self, tcp):
        if self.target_xyz is None:
            self.val_target.setText('Target: (belum ada, kirim perintah dulu)')
            self.val_actual.setText('Aktual: %.4f, %.4f, %.4f m' % tcp[:3])
            self.val_error.setText('Selisih: -')
            self.val_verdict.setText('-')
            return
        t = self.target_xyz
        err_mm = 1000.0 * math.sqrt(sum((a - b) ** 2 for a, b in zip(t, tcp[:3])))
        self.val_target.setText('Target: %.4f, %.4f, %.4f m' % t)
        self.val_actual.setText('Aktual: %.4f, %.4f, %.4f m' % tcp[:3])
        self.val_error.setText('Selisih: %.2f mm' % err_mm)
        ok = err_mm <= self.tol.value()
        self.val_verdict.setText('SAMPAI' if ok else 'BELUM SAMPAI')
        self.val_verdict.setStyleSheet(
            'font-size: 18px; font-weight: bold; color: %s;' % ('#1e8449' if ok else '#d35400'))


def main():
    rclpy.init()
    node = GuiNode()
    app = QApplication(sys.argv)
    win = MainWindow(node)
    # Spin di thread sendiri agar semua pesan diproses; callback hanya mengisi atribut yang dibaca timer GUI.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    win.show()
    code = app.exec_() if hasattr(app, 'exec_') else app.exec()
    executor.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
