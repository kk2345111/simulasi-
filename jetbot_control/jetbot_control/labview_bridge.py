"""
================================================================
labview_bridge.py  —  ROS 2 Node: LabVIEW UDP Bridge
JetBot AI Kit Waveshare  |  TA Motion Control
================================================================
FUNGSI:
  Jembatan UDP antara LabVIEW (Windows) dan ROS 2 (Docker).
  Menerima parameter dari LabVIEW, mempublish ke /labview_params.
  Menerima data robot dari topic ROS 2, kirim balik ke LabVIEW.

ALUR KOMUNIKASI:
  LabVIEW (Windows)
      │ UDP port 5052 (kirim parameter)
      ▼
  labview_bridge (Docker)
      │ publish /labview_params
      ▼
  pid_node (ubah Kp Ki Kd)
  kbbc_node (ubah mode)

  robot_state + error + motor ──► labview_bridge
      │ UDP port 5053
      ▼
  LabVIEW (terima data, tampilkan grafik)

FORMAT UDP TERIMA (dari LabVIEW, 64 byte, 8 x double big-endian):
  [0] kp_R   [1] ki_R   [2] kd_R
  [3] kp_L   [4] ki_L   [5] kd_L
  [6] mode_reset  (9=RESET, 99=STOP)
  [7] sim_type    (0=KBBC Only, 1=KBBC+PID)

FORMAT UDP KIRIM (ke LabVIEW, string CSV):
  x,y,theta,v,w,ex,ey,eth,volt_L,volt_R,vr,tau_L,tau_R,sim_type,drift

DEBUG PRINT:
  Setiap paket UDP yang diterima dari LabVIEW langsung di-print
  termasuk mode, semua gains, dan perintah reset/stop.
================================================================
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, Int32
import socket
import struct
import threading


# ── Konfigurasi UDP ──────────────────────────────────────────────
LISTEN_IP   = '0.0.0.0'    # terima dari semua interface (termasuk host Windows)
LISTEN_PORT = 5052
SEND_PORT   = 5053
MAX_VOLT    = 7.4


class LabViewBridge(Node):

    def __init__(self):
        super().__init__('labview_bridge')

        self.declare_parameter('listen_port', LISTEN_PORT)
        self.declare_parameter('send_port',   SEND_PORT)
        lport = self.get_parameter('listen_port').value
        self.sport = self.get_parameter('send_port').value

        # ── UDP socket ───────────────────────────────────────
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((LISTEN_IP, lport))
        self.sock.settimeout(0.5)
        self.labview_addr = None   # di-set saat paket pertama diterima

        # ── Buffer data robot (untuk dikirim ke LabVIEW) ─────
        self.data_buf = {
            'x':0.0,'y':0.0,'th':0.0,'v':0.0,'w':0.0,
            'ex':0.0,'ey':0.0,'eth':0.0,
            'volt_L':0.0,'volt_R':0.0,
            'vr':0.0,'tau_L':0.0,'tau_R':0.0,
            'sim_type':0,'drift':0.0,
        }

        # ── Publishers ───────────────────────────────────────
        self.pub_lv    = self.create_publisher(
            Float64MultiArray, '/labview_params', 10)
        self.pub_ctrl  = self.create_publisher(
            Int32, '/sim_control', 10)

        # ── Subscribers ──────────────────────────────────────
        self.create_subscription(
            Float64MultiArray, '/robot_state',
            lambda m: self._upd('x',m.data[0],'y',m.data[1],
                                'th',m.data[2],'v',m.data[3],'w',m.data[4])
            if len(m.data)>=5 else None, 10)
        self.create_subscription(
            Float64MultiArray, '/error_state',
            lambda m: self._upd('ex',m.data[0],'ey',m.data[1],
                                'eth',m.data[2],'vr',m.data[3])
            if len(m.data)>=4 else None, 10)
        self.create_subscription(
            Float64MultiArray, '/motor_voltage',
            lambda m: self._upd('volt_L',m.data[0],'volt_R',m.data[1])
            if len(m.data)>=2 else None, 10)
        self.create_subscription(
            Float64MultiArray, '/motor_state',
            lambda m: self._upd('tau_R',m.data[0],'tau_L',m.data[1])
            if len(m.data)>=2 else None, 10)
        self.create_subscription(
            Float64MultiArray, '/odom_est',
            lambda m: self._upd('drift',m.data[7])
            if len(m.data)>=8 else None, 10)

        # ── Thread UDP listen (non-blocking terhadap ROS spin) ─
        self._stop_udp = False
        self.udp_thread = threading.Thread(target=self._udp_loop, daemon=True)
        self.udp_thread.start()

        # ── Timer kirim data ke LabVIEW (100ms = 10Hz) ───────
        self.timer_send = self.create_timer(0.1, self._send_to_labview)

        self.get_logger().info(
            'labview_bridge siap.\n'
            '  Listen UDP : %s:%d\n'
            '  Send back  : port %d\n'
            '  Format RX  : 8 x double big-endian (64 byte)\n'
            '  Format TX  : CSV string' %
            (LISTEN_IP, lport, self.sport))

    def _upd(self, *pairs):
        """Helper update buffer dengan pasangan key-value."""
        it = iter(pairs)
        for k, v in zip(it, it):
            self.data_buf[k] = v

    def _udp_loop(self):
        """Thread terima UDP dari LabVIEW."""
        while not self._stop_udp:
            try:
                data, addr = self.sock.recvfrom(1024)
                self.labview_addr = (addr[0], self.sport)

                if len(data) < 64:
                    continue

                # Parse 8 double big-endian
                u = struct.unpack('>dddddddd', data[0:64])
                kp_R       = u[0];  ki_R = u[1];  kd_R = u[2]
                kp_L       = u[3];  ki_L = u[4];  kd_L = u[5]
                mode_reset = int(u[6])
                sim_type   = int(u[7])

                # ── Debug print setiap paket UDP ──────────────
                mode_str = 'KBBC+PID' if sim_type == 1 else 'KBBC Only'
                self.get_logger().info(
                    '[UDP RX dari %s:%d]\n'
                    '  Mode     : %s (sim_type=%d)\n'
                    '  Gains R  : Kp=%.4f  Ki=%.4f  Kd=%.4f\n'
                    '  Gains L  : Kp=%.4f  Ki=%.4f  Kd=%.4f\n'
                    '  Perintah : reset=%d%s' % (
                        addr[0], addr[1], mode_str, sim_type,
                        kp_R, ki_R, kd_R,
                        kp_L, ki_L, kd_L,
                        mode_reset,
                        '  ← RESET!' if mode_reset==9 else
                        ('  ← STOP!' if mode_reset==99 else '')
                    ))

                # ── Publish /labview_params ───────────────────
                msg = Float64MultiArray()
                msg.data = [kp_R, ki_R, kd_R,
                            kp_L, ki_L, kd_L,
                            float(mode_reset), float(sim_type)]
                self.pub_lv.publish(msg)

                # ── Publish /sim_control untuk reset/stop ─────
                if mode_reset in (9, 99):
                    ctrl = Int32()
                    ctrl.data = mode_reset
                    self.pub_ctrl.publish(ctrl)

                self.data_buf['sim_type'] = sim_type

            except socket.timeout:
                pass
            except Exception as e:
                self.get_logger().warn('UDP error: %s' % str(e))

    def _send_to_labview(self):
        """Kirim data robot ke LabVIEW setiap 100ms."""
        if self.labview_addr is None:
            return
        b = self.data_buf
        pwL = b['volt_L'] * (100.0 / MAX_VOLT)
        pwR = b['volt_R'] * (100.0 / MAX_VOLT)
        msg_str = (
            '%.3f,%.3f,%.3f,'    # x, y, theta
            '%.3f,%.3f,'         # v, w
            '%.3f,%.3f,%.3f,'   # ex, ey, eth
            '%.3f,%.3f,'         # pwm_L, pwm_R
            '%.3f,%.4f,%.4f,'   # vr, tau_L, tau_R
            '%d,%.4f'            # sim_type, drift
        ) % (
            b['x'], b['y'], b['th'],
            b['v'], b['w'],
            b['ex'], b['ey'], b['eth'],
            pwL, pwR,
            b['vr'], b['tau_L'], b['tau_R'],
            b['sim_type'], b['drift']
        )
        try:
            self.sock.sendto(msg_str.encode(), self.labview_addr)
        except Exception:
            pass

    def destroy_node(self):
        self._stop_udp = True
        self.sock.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LabViewBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
