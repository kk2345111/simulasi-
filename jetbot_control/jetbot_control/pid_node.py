"""
================================================================
pid_node.py  —  ROS 2 Node: PID Motor Controller (Inner Loop)
JetBot AI Kit Waveshare  |  TA Motion Control
================================================================
FUNGSI:
  Mengkonversi perintah kecepatan roda (rad/s) dari KBBC menjadi
  tegangan voltase motor (V) menggunakan feed-forward + PID.
  Ini adalah INNER LOOP dari sistem cascade control.

SUBSCRIBE:
  /wheel_cmd          [Float64MultiArray]  dari kbbc_node
    data: [w_R_req, w_L_req]  (rad/s yang diminta)

  /wheel_speed_plant  [Float64MultiArray]  dari plant_node
    data: [w_R_act, w_L_act]  (rad/s aktual dari fisika)
    CATATAN: Ini dari plant langsung, BUKAN dari encoder.
             Sesuai struktur Simulink jurnal (Demirbas 2017).

  /labview_params     [Float64MultiArray]  dari labview_bridge
    data: [kpR, kiR, kdR, kpL, kiL, kdL, mode_reset, sim_type]

  /sim_control        [Int32]
    9=reset, 99=stop

PUBLISH:
  /motor_voltage      [Float64MultiArray]
    data: [volt_L, volt_R]

STRUKTUR VOLTASE [FIX-PID-1, FIX-PID-2]:
  Mode KBBC Only (sim_type=0):
    volt = Kb*N*w_req + Ra*I_BIAS   (feed-forward + bias)

  Mode KBBC+PID (sim_type=1):
    volt = Kb*N*w_req + Ra*I_BIAS   (feed-forward + bias)
         + Kp*err + Ki*integral + Kd*derivative   (PID)
================================================================
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int32

from jetbot_control.pid_controller import MotorPIDController, scale_volt
from jetbot_control.robot_plant import MAX_VOLT


class PIDNode(Node):

    def __init__(self):
        super().__init__('pid_node')

        # ── Parameter default ────────────────────────────────
        self.declare_parameter('kp_R', 0.1)
        self.declare_parameter('ki_R', 0.02)
        self.declare_parameter('kd_R', 0.005)
        self.declare_parameter('kp_L', 0.1)
        self.declare_parameter('ki_L', 0.02)
        self.declare_parameter('kd_L', 0.005)
        self.declare_parameter('sim_type', 0)   # 0=KBBC Only, 1=KBBC+PID
        self.declare_parameter('dt', 0.01)

        kp_R = self.get_parameter('kp_R').value
        ki_R = self.get_parameter('ki_R').value
        kd_R = self.get_parameter('kd_R').value
        kp_L = self.get_parameter('kp_L').value
        ki_L = self.get_parameter('ki_L').value
        kd_L = self.get_parameter('kd_L').value
        self.sim_type = self.get_parameter('sim_type').value
        self.dt       = self.get_parameter('dt').value

        # ── Inisialisasi PID ─────────────────────────────────
        self.pid_R = MotorPIDController(Kp=kp_R, Ki=ki_R, Kd=kd_R, side='R')
        self.pid_L = MotorPIDController(Kp=kp_L, Ki=ki_L, Kd=kd_L, side='L')

        # State (dari subscriber)
        self.w_R_req = 0.0;  self.w_L_req = 0.0
        self.w_R_act = 0.0;  self.w_L_act = 0.0
        self.running  = False
        self.cmd_ready = False

        # ── Publisher ────────────────────────────────────────
        self.pub_volt = self.create_publisher(
            Float64MultiArray, '/motor_voltage', 10)

        # ── Subscribers ──────────────────────────────────────
        self.sub_cmd = self.create_subscription(
            Float64MultiArray, '/wheel_cmd',
            self._cb_wheelcmd, 10)
        self.sub_act = self.create_subscription(
            Float64MultiArray, '/wheel_speed_plant',
            self._cb_wheelact, 10)
        self.sub_lv = self.create_subscription(
            Float64MultiArray, '/labview_params',
            self._cb_labview, 10)
        self.sub_ctrl = self.create_subscription(
            Int32, '/sim_control', self._cb_control, 10)

        # ── Timer 10ms ───────────────────────────────────────
        self.timer = self.create_timer(self.dt, self._timer_cb)

        self.get_logger().info(
            'pid_node siap. sim_type=%d '
            '(0=KBBC Only, 1=KBBC+PID)' % self.sim_type)

    def _cb_wheelcmd(self, msg):
        """Terima perintah kecepatan roda dari kbbc_node."""
        if len(msg.data) >= 2:
            self.w_R_req = msg.data[0]
            self.w_L_req = msg.data[1]
            self.cmd_ready = True
            if not self.running:
                self.running = True

    def _cb_wheelact(self, msg):
        """Terima kecepatan roda aktual dari plant_node."""
        if len(msg.data) >= 2:
            self.w_R_act = msg.data[0]
            self.w_L_act = msg.data[1]

    def _cb_labview(self, msg):
        """
        Terima parameter dari LabVIEW lewat labview_bridge.
        data: [kpR, kiR, kdR, kpL, kiL, kdL, mode_reset, sim_type]
        """
        if len(msg.data) >= 8:
            kp_R = msg.data[0];  ki_R = msg.data[1];  kd_R = msg.data[2]
            kp_L = msg.data[3];  ki_L = msg.data[4];  kd_L = msg.data[5]
            mode_reset = int(msg.data[6])
            sim_type   = int(msg.data[7])

            # Update gains PID
            self.pid_R.update_gains(kp_R, ki_R, kd_R)
            self.pid_L.update_gains(kp_L, ki_L, kd_L)
            self.sim_type = sim_type

            # Debug print saat terima dari LabVIEW
            mode_str = 'KBBC+PID' if sim_type == 1 else 'KBBC Only'
            self.get_logger().info(
                '[LabVIEW] mode=%s | '
                'KpR=%.4f KiR=%.4f KdR=%.4f | '
                'KpL=%.4f KiL=%.4f KdL=%.4f | '
                'reset=%d' %
                (mode_str,
                 kp_R, ki_R, kd_R,
                 kp_L, ki_L, kd_L,
                 mode_reset))

    def _cb_control(self, msg):
        """Reset atau stop."""
        cmd = msg.data
        if cmd == 9:
            self.pid_R.reset()
            self.pid_L.reset()
            self.w_R_req = 0.0;  self.w_L_req = 0.0
            self.w_R_act = 0.0;  self.w_L_act = 0.0
            self.running   = False
            self.cmd_ready = False
            self.get_logger().info('RESET — PID integral di-nol-kan')
        elif cmd == 99:
            self.running = False
            self.get_logger().info('STOP diterima')

    def _timer_cb(self):
        """Hitung voltase motor dan publish."""
        if not (self.running and self.cmd_ready):
            # Publish voltase 0 agar plant tidak bergerak liar
            msg = Float64MultiArray()
            msg.data = [0.0, 0.0]
            self.pub_volt.publish(msg)
            return

        # Hitung voltase dengan feed-forward + PID [FIX-PID-1,2,3]
        volt_R = self.pid_R.compute(
            self.w_R_req, self.w_R_act, self.sim_type, self.dt)
        volt_L = self.pid_L.compute(
            self.w_L_req, self.w_L_act, self.sim_type, self.dt)

        # Scaling proporsional saat saturasi [FIX-M1]
        volt_R, volt_L = scale_volt(volt_R, volt_L, MAX_VOLT)

        msg = Float64MultiArray()
        msg.data = [volt_L, volt_R]
        self.pub_volt.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PIDNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
