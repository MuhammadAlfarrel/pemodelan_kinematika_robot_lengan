#!/usr/bin/env python3
"""Jembatan digital twin: /joint_states master -> robot cermin di Gazebo (/sim).

Arah data hanya satu: master (servo asli + mock) memerintah, Gazebo mengikuti. Setiap pesan
master langsung diteruskan (dipicu pesan, bukan timer) supaya jeda minimal.

Keluaran:
  /sim/twin_follower/commands  perintah posisi untuk Gazebo (urutan = parameter `joints`)
  /twin/sync_error             JointState, position = master - Gazebo (rad) per joint
  /twin/status                 ringkasan: status, laju & latensi master, selisih Gazebo, gripper
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

DEFAULT_JOINTS = [
    'Revolute 6', 'Revolute 7', 'Revolute 8', 'Revolute 9', 'Revolute 10', 'Revolute 19',
    'Revolute 17', 'Revolute 18',
]

WAIT, SYNC, LIVE, LOST = 'MENUNGGU_MASTER', 'SINKRONISASI', 'LIVE', 'MASTER_HILANG'


class TwinBridge(Node):
    def __init__(self):
        super().__init__('twin_bridge')
        self.joints = list(self.declare_parameter('joints', DEFAULT_JOINTS).value)
        self.gripper_joints = list(
            self.declare_parameter('gripper_joints', ['Revolute 17', 'Revolute 18']).value)
        self.sync_duration = self.declare_parameter('sync_duration', 2.0).value
        self.master_timeout = self.declare_parameter('master_timeout', 0.5).value
        self.grip_threshold = self.declare_parameter('gripper_block_threshold', 0.01).value
        status_period = self.declare_parameter('status_period', 1.0).value

        # Antrean 1: selalu pakai pesan terbaru, tidak menumpuk pesan lama.
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub_cmd = self.create_publisher(Float64MultiArray, '/sim/twin_follower/commands', qos)
        self.pub_err = self.create_publisher(JointState, '/twin/sync_error', 10)
        self.pub_status = self.create_publisher(String, '/twin/status', 10)
        self.create_subscription(JointState, '/joint_states', self._on_master, qos)
        self.create_subscription(JointState, '/sim/joint_states', self._on_sim, qos)
        self.create_timer(status_period, self._on_status)

        self.master = {}
        self.sim = {}
        self.state = WAIT
        self.sync_start = None
        self.sync_from = None
        self.last_master = None
        self.last_cmd = None
        self.arm_err_max = 0.0     # rad, selisih lengan terbesar sejak status terakhir
        self.grip_err = 0.0
        self.n_master = 0
        self.lat_sum = 0.0
        self.lat_max = 0.0
        self.get_logger().info('Menunggu /joint_states master dan /sim/joint_states Gazebo ...')

    # ------------------------------------------------------------------ master
    def _on_master(self, msg):
        now = self.get_clock().now()
        for name, pos in zip(msg.name, msg.position):
            self.master[name] = pos
        if any(j not in self.master for j in self.joints):
            return
        latency = (now - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-6
        self.n_master += 1
        self.lat_sum += latency
        self.lat_max = max(self.lat_max, latency)
        self.last_master = now

        target = [self.master[j] for j in self.joints]
        if self.state in (WAIT, LOST):
            # Mulai dari pose Gazebo sekarang (atau nol) lalu bergerak pelan ke pose master.
            self.sync_from = [self.sim.get(j, 0.0) for j in self.joints]
            self.sync_start = now
            self._set_state(SYNC)
        if self.state == SYNC:
            a = (now - self.sync_start).nanoseconds * 1e-9 / max(self.sync_duration, 1e-3)
            if a >= 1.0:
                self._set_state(LIVE)
            else:
                s = a * a * (3.0 - 2.0 * a)
                target = [f + s * (t - f) for f, t in zip(self.sync_from, target)]
        self.last_cmd = target
        self.pub_cmd.publish(Float64MultiArray(data=target))

    # ------------------------------------------------------------------ gazebo
    def _on_sim(self, msg):
        for name, pos in zip(msg.name, msg.position):
            self.sim[name] = pos
        if self.state != LIVE:
            return
        err = JointState()
        err.header.stamp = self.get_clock().now().to_msg()
        for j in self.joints:
            if j in self.master and j in self.sim:
                e = self.master[j] - self.sim[j]
                err.name.append(j)
                err.position.append(e)
                if j in self.gripper_joints:
                    self.grip_err = max(self.grip_err, abs(e))
                else:
                    self.arm_err_max = max(self.arm_err_max, abs(e))
        self.pub_err.publish(err)

    # ------------------------------------------------------------------ status
    def _on_status(self):
        now = self.get_clock().now()
        if (self.state in (SYNC, LIVE) and self.last_master is not None and
                (now - self.last_master).nanoseconds * 1e-9 > self.master_timeout):
            # Gazebo menahan perintah terakhir; saat master kembali akan disinkronkan ulang.
            self._set_state(LOST)

        n = self.n_master
        rate = n / max(self.get_parameter('status_period').value, 1e-3)
        lat_avg = self.lat_sum / n if n else float('nan')
        grip = ('TERTAHAN (objek terjepit?)' if self.grip_err > self.grip_threshold
                else 'bebas')
        text = ('%s | master %.0f Hz, latensi rata2 %.2f ms maks %.2f ms | '
                'selisih Gazebo lengan maks %.2f deg | gripper %s' % (
                    self.state, rate, lat_avg, self.lat_max,
                    math.degrees(self.arm_err_max), grip))
        self.pub_status.publish(String(data=text))
        self.n_master = 0
        self.lat_sum = 0.0
        self.lat_max = 0.0
        self.arm_err_max = 0.0
        self.grip_err = 0.0

    def _set_state(self, state):
        if state != self.state:
            self.get_logger().info('Status twin: %s -> %s' % (self.state, state))
            self.state = state


def main():
    rclpy.init()
    node = TwinBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
