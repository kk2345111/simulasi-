"""
================================================================
trajectory_node.py  —  ROS 2 Node: Trajectory Generator
JetBot AI Kit Waveshare  |  TA Motion Control
================================================================
FUNGSI:
  Menghitung dan mempublish state referensi trajektori belah
  ketupat (diamond) setiap control step (10ms).

PUBLISH:
  /reference_state  [Float64MultiArray]
    data: [xr, yr, thr, vr, wr, elapsed_time]
    index:  0    1    2    3   4       5

SUBSCRIBE:
  /sim_control  [Int32]
    0 = jalan normal
    9 = RESET (mulai dari t=0)
   99 = STOP node

PARAMETER NODE (bisa diset lewat launch):
  scale_k : float  = 1.5   (ukuran diamond dalam meter)
  omega   : float  = 0.1   (kecepatan angular trajektori rad/s)
  dt      : float  = 0.01  (control step 10ms)

CARA JALANKAN:
  ros2 run jetbot_control trajectory_node
  atau lewat launch file simulasi_full.launch.py
================================================================
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int32

# Import modul trajektori yang sudah ada
from jetbot_control.trajectory_generator import TrajectoryGenerator


class TrajectoryNode(Node):

    def __init__(self):
        super().__init__('trajectory_node')

        # ── Deklarasi parameter ──────────────────────────────
        self.declare_parameter('scale_k', 1.5)
        self.declare_parameter('omega',   0.1)
        self.declare_parameter('dt',      0.01)

        scale_k = self.get_parameter('scale_k').value
        omega   = self.get_parameter('omega').value
        self.dt = self.get_parameter('dt').value

        # ── Inisialisasi trajektori ──────────────────────────
        self.traj    = TrajectoryGenerator(scale=scale_k, omega=omega)
        self.elapsed = 0.0
        self.running = True

        # ── Publisher ────────────────────────────────────────
        self.pub_ref = self.create_publisher(
            Float64MultiArray, '/reference_state', 10)

        # ── Subscriber ───────────────────────────────────────
        self.sub_ctrl = self.create_subscription(
            Int32, '/sim_control', self._cb_control, 10)

        # ── Timer 10ms ───────────────────────────────────────
        self.timer = self.create_timer(self.dt, self._timer_cb)

        self.get_logger().info(
            'trajectory_node siap. '
            'k=%.2f m  omega=%.3f rad/s  T=%.1f s' %
            (scale_k, omega, self.traj.period))

    def _cb_control(self, msg):
        """Terima perintah reset atau stop."""
        cmd = msg.data
        if cmd == 9:
            self.elapsed = 0.0
            self.running = True
            self.get_logger().info('RESET — elapsed kembali ke 0')
        elif cmd == 99:
            self.running = False
            self.get_logger().info('STOP diterima')

    def _timer_cb(self):
        """Publish state referensi setiap 10ms."""
        if not self.running:
            return

        self.elapsed += self.dt
        xr, yr, thr, vr, wr = self.traj.get_state(self.elapsed)

        msg = Float64MultiArray()
        msg.data = [xr, yr, thr, vr, wr, self.elapsed]
        self.pub_ref.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
