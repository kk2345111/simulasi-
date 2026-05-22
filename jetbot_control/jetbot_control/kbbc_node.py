"""
================================================================
kbbc_node.py  —  ROS 2 Node: KBBC Controller (Outer Loop)
JetBot AI Kit Waveshare  |  TA Motion Control
================================================================
FUNGSI:
  Menghitung error postur (ex, ey, eth) dan perintah kecepatan
  (v_cmd, w_cmd) dari posisi robot vs referensi trajektori.
  Ini adalah OUTER LOOP dari sistem cascade control.

SUBSCRIBE:
  /reference_state  [Float64MultiArray]  dari trajectory_node
    data: [xr, yr, thr, vr, wr, elapsed]

  /robot_state      [Float64MultiArray]  dari plant_node
    data: [x, y, theta, v_rob, w_rob]

  /sim_control      [Int32]
    9=reset, 99=stop

PUBLISH:
  /cmd_vel          [Float64MultiArray]
    data: [v_cmd, w_cmd]

  /error_state      [Float64MultiArray]
    data: [ex, ey, eth, vr, wr]
    (diteruskan ke pid_node dan logger_node)

  /wheel_cmd        [Float64MultiArray]
    data: [w_R_req, w_L_req]  (rad/s yang diminta ke setiap roda)

PENJELASAN KBBC (Kanayama 1990, dikutip Demirbas 2017):
  Error postur (Eq.30):
    ex  =  cos(th)*(xr-x) + sin(th)*(yr-y)
    ey  = -sin(th)*(xr-x) + cos(th)*(yr-y)
    eth =  atan2(sin(thr-th), cos(thr-th))

  Hukum kontrol (Eq.31 + FIX dead zone):
    v_cmd = vr*cos(eth) + Kx*ex
    w_cmd = wr + vr*(Ky*ey + Ktheta*sin(eth)) + Kdirect*eth

  [FIX-KBBC-1] Kdirect memastikan robot bisa koreksi orientasi
  bahkan saat vr=0 (di sudut trajektori diamond).
================================================================
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int32

from jetbot_control.kbbc_controller import KBBCController
from jetbot_control.robot_plant import R, L


class KBBCNode(Node):

    def __init__(self):
        super().__init__('kbbc_node')

        # ── Deklarasi parameter KBBC ─────────────────────────
        self.declare_parameter('Kx',      0.5)
        self.declare_parameter('Ky',      3.0)
        self.declare_parameter('Ktheta',  0.5)
        self.declare_parameter('Kdirect', 0.3)
        self.declare_parameter('dt',      0.01)

        Kx      = self.get_parameter('Kx').value
        Ky      = self.get_parameter('Ky').value
        Ktheta  = self.get_parameter('Ktheta').value
        Kdirect = self.get_parameter('Kdirect').value
        self.dt = self.get_parameter('dt').value

        # ── Inisialisasi KBBC ────────────────────────────────
        self.kbbc = KBBCController(
            Kx=Kx, Ky=Ky, Ktheta=Ktheta, K_direct=Kdirect)

        # State robot (dari subscriber)
        self.x  = 0.0; self.y  = 0.0; self.th = 0.0
        self.xr = 0.0; self.yr = 0.0; self.thr = 0.0
        self.vr = 0.0; self.wr = 0.0

        self.running    = False
        self.ref_ready  = False
        self.state_ready = False

        # ── Publishers ───────────────────────────────────────
        self.pub_cmdvel   = self.create_publisher(
            Float64MultiArray, '/cmd_vel', 10)
        self.pub_error    = self.create_publisher(
            Float64MultiArray, '/error_state', 10)
        self.pub_wheelcmd = self.create_publisher(
            Float64MultiArray, '/wheel_cmd', 10)

        # ── Subscribers ──────────────────────────────────────
        self.sub_ref = self.create_subscription(
            Float64MultiArray, '/reference_state', self._cb_ref, 10)
        self.sub_state = self.create_subscription(
            Float64MultiArray, '/robot_state', self._cb_state, 10)
        self.sub_ctrl = self.create_subscription(
            Int32, '/sim_control', self._cb_control, 10)

        # ── Timer 10ms ───────────────────────────────────────
        self.timer = self.create_timer(self.dt, self._timer_cb)

        self.get_logger().info(
            'kbbc_node siap. '
            'Kx=%.2f Ky=%.2f Ktheta=%.2f Kdirect=%.2f' %
            (Kx, Ky, Ktheta, Kdirect))

    def _cb_ref(self, msg):
        """Terima state referensi dari trajectory_node."""
        if len(msg.data) >= 5:
            self.xr  = msg.data[0]
            self.yr  = msg.data[1]
            self.thr = msg.data[2]
            self.vr  = msg.data[3]
            self.wr  = msg.data[4]
            self.ref_ready = True
            if not self.running and self.state_ready:
                self.running = True

    def _cb_state(self, msg):
        """Terima state robot dari plant_node."""
        if len(msg.data) >= 3:
            self.x   = msg.data[0]
            self.y   = msg.data[1]
            self.th  = msg.data[2]
            self.state_ready = True

    def _cb_control(self, msg):
        """Reset atau stop."""
        cmd = msg.data
        if cmd == 9:
            self.kbbc.reset()
            self.running     = False
            self.ref_ready   = False
            self.state_ready = False
            self.get_logger().info('RESET')
        elif cmd == 99:
            self.running = False
            self.get_logger().info('STOP diterima')

    def _timer_cb(self):
        """Hitung KBBC dan publish perintah kecepatan."""
        if not (self.running and self.ref_ready and self.state_ready):
            return

        # Eq.30 — hitung error postur
        ex, ey, eth = self.kbbc.compute_error(
            self.x, self.y, self.th,
            self.xr, self.yr, self.thr)

        # Eq.31 + FIX-KBBC-1 — hitung v_cmd, w_cmd
        v_cmd, w_cmd = self.kbbc.compute_velocity(
            ex, ey, eth, self.vr, self.wr, self.dt)

        # Inverse kinematics → kecepatan roda
        w_R_req, w_L_req = self.kbbc.inverse_kinematics(v_cmd, w_cmd, R, L)

        # ── Publish cmd_vel ──────────────────────────────────
        msg_vel = Float64MultiArray()
        msg_vel.data = [v_cmd, w_cmd]
        self.pub_cmdvel.publish(msg_vel)

        # ── Publish error state ──────────────────────────────
        msg_err = Float64MultiArray()
        msg_err.data = [ex, ey, eth, self.vr, self.wr]
        self.pub_error.publish(msg_err)

        # ── Publish wheel command ────────────────────────────
        msg_whl = Float64MultiArray()
        msg_whl.data = [w_R_req, w_L_req]
        self.pub_wheelcmd.publish(msg_whl)


def main(args=None):
    rclpy.init(args=args)
    node = KBBCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
