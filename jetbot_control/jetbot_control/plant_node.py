"""
================================================================
plant_node.py  —  ROS 2 Node: Robot Plant Simulator
JetBot AI Kit Waveshare  |  TA Motion Control
================================================================
FUNGSI:
  Mensimulasikan fisika robot (Lagrangian dynamics + motor DC).
  Menerima voltase motor, mengembalikan state robot.
  Ini menggantikan hardware JetBot nyata selama simulasi.

SUBSCRIBE:
  /motor_voltage  [Float64MultiArray]
    data: [volt_L, volt_R]

  /sim_control    [Int32]
    9=reset, 99=stop

PUBLISH:
  /robot_state    [Float64MultiArray]
    data: [x, y, theta, v_rob, w_rob]
    index: 0  1    2      3      4

  /motor_state    [Float64MultiArray]
    data: [tau_R, tau_L, i_R, i_L, omR_plant, omL_plant]
    index:   0      1     2    3       4           5

  /wheel_speed_plant  [Float64MultiArray]
    data: [omR, omL]   — untuk feedback PID (dari plant langsung)

CATATAN PENTING:
  Feedback ke PID diambil dari /wheel_speed_plant (plant langsung),
  BUKAN dari encoder. Ini sesuai struktur Simulink di jurnal
  Demirbas dan Kalyoncu (2017).
  Encoder hanya untuk odometri (sensor_node).
================================================================
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int32

from jetbot_control.robot_plant import RobotPlant


class PlantNode(Node):

    def __init__(self):
        super().__init__('plant_node')

        # ── Deklarasi parameter ──────────────────────────────
        self.declare_parameter('x0',  0.0)
        self.declare_parameter('y0',  0.0)
        self.declare_parameter('th0', 0.0)
        self.declare_parameter('dt',  0.01)

        x0  = self.get_parameter('x0').value
        y0  = self.get_parameter('y0').value
        th0 = self.get_parameter('th0').value
        self.dt = self.get_parameter('dt').value

        # ── Inisialisasi plant ───────────────────────────────
        self.robot   = RobotPlant(x0, y0, th0)
        self.volt_L  = 0.0
        self.volt_R  = 0.0
        self.running = False   # tunggu sinyal pertama dari motor_voltage

        # ── Publishers ───────────────────────────────────────
        self.pub_state  = self.create_publisher(
            Float64MultiArray, '/robot_state', 10)
        self.pub_motor  = self.create_publisher(
            Float64MultiArray, '/motor_state', 10)
        self.pub_wheels = self.create_publisher(
            Float64MultiArray, '/wheel_speed_plant', 10)

        # ── Subscribers ──────────────────────────────────────
        self.sub_volt = self.create_subscription(
            Float64MultiArray, '/motor_voltage', self._cb_volt, 10)
        self.sub_ctrl = self.create_subscription(
            Int32, '/sim_control', self._cb_control, 10)

        # ── Timer 10ms ───────────────────────────────────────
        self.timer = self.create_timer(self.dt, self._timer_cb)

        self.get_logger().info(
            'plant_node siap. Posisi awal: '
            'x0=%.2f y0=%.2f th0=%.2f' % (x0, y0, th0))

    def _cb_volt(self, msg):
        """Terima perintah voltase dari pid_node."""
        if len(msg.data) >= 2:
            self.volt_L = msg.data[0]
            self.volt_R = msg.data[1]
            self.running = True   # mulai simulasi begitu dapat voltase

    def _cb_control(self, msg):
        """Reset atau stop."""
        cmd = msg.data
        if cmd == 9:
            x0  = self.get_parameter('x0').value
            y0  = self.get_parameter('y0').value
            th0 = self.get_parameter('th0').value
            self.robot.reset(x0, y0, th0)
            self.volt_L = 0.0
            self.volt_R = 0.0
            self.running = False
            self.get_logger().info('RESET — posisi robot kembali ke awal')
        elif cmd == 99:
            self.running = False
            self.get_logger().info('STOP diterima')

    def _timer_cb(self):
        """Jalankan satu langkah fisika dan publish hasilnya."""
        if not self.running:
            return

        # ── Langkah fisika Lagrangian (RK4 internal) ─────────
        v, w, x, y, th, tau_R, tau_L = self.robot.step(
            self.volt_L, self.volt_R, self.dt)

        omR, omL = self.robot.wheel_speeds

        # ── Publish robot state ──────────────────────────────
        msg_state = Float64MultiArray()
        msg_state.data = [x, y, th, v, w]
        self.pub_state.publish(msg_state)

        # ── Publish motor state ──────────────────────────────
        msg_motor = Float64MultiArray()
        msg_motor.data = [
            tau_R, tau_L,
            self.robot.i_R, self.robot.i_L,
            omR, omL
        ]
        self.pub_motor.publish(msg_motor)

        # ── Publish kecepatan roda (untuk feedback PID) ──────
        msg_wheels = Float64MultiArray()
        msg_wheels.data = [omR, omL]
        self.pub_wheels.publish(msg_wheels)


def main(args=None):
    rclpy.init(args=args)
    node = PlantNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
