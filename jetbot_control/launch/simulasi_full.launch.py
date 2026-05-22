"""
================================================================
simulasi_full.launch.py  —  Launch File Simulasi Lengkap
JetBot AI Kit Waveshare  |  TA Motion Control
================================================================
Menjalankan semua node simulasi sekaligus:

  trajectory_node   → /reference_state
  plant_node        ← /motor_voltage
                    → /robot_state, /motor_state, /wheel_speed_plant
  kbbc_node         ← /reference_state, /robot_state
                    → /cmd_vel, /error_state, /wheel_cmd
  pid_node          ← /wheel_cmd, /wheel_speed_plant, /labview_params
                    → /motor_voltage
  sensor_node       ← /wheel_speed_plant, /motor_voltage, /robot_state
                    → /odom_est
  logger_node       ← semua topic → CSV file
  labview_bridge    ← UDP LabVIEW → /labview_params, /sim_control

CARA JALANKAN:
  # Di dalam Docker container:
  source /opt/ros/humble/install/setup.bash
  source /ta_jetbot_ws/install/setup.bash
  ros2 launch jetbot_control simulasi_full.launch.py

  # Atau dengan parameter:
  ros2 launch jetbot_control simulasi_full.launch.py sim_type:=1

  # Hanya KBBC (sim_type=0):
  ros2 launch jetbot_control simulasi_full.launch.py sim_type:=0

TOPOLOGI TOPIC:
  trajectory_node ─── /reference_state ──────► kbbc_node
                                                    │
  plant_node ──── /robot_state ──────────────► kbbc_node
  plant_node ──── /wheel_speed_plant ────────► pid_node
  plant_node ──── /wheel_speed_plant ────────► sensor_node
  plant_node ──── /robot_state ──────────────► sensor_node
  plant_node ──── /motor_state ──────────────► logger_node

  kbbc_node ──── /wheel_cmd ─────────────────► pid_node
  kbbc_node ──── /error_state ───────────────► logger_node

  pid_node ──── /motor_voltage ──────────────► plant_node
  pid_node ──── /motor_voltage ──────────────► sensor_node

  sensor_node ── /odom_est ──────────────────► logger_node

  labview_bridge ── /labview_params ─────────► pid_node
  labview_bridge ── /sim_control ────────────► semua node
================================================================
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── Argumen launch ───────────────────────────────────────
    sim_type_arg = DeclareLaunchArgument(
        'sim_type', default_value='0',
        description='0=KBBC Only, 1=KBBC+PID')

    kp_arg = DeclareLaunchArgument(
        'kp', default_value='0.1',
        description='PID proportional gain')

    ki_arg = DeclareLaunchArgument(
        'ki', default_value='0.02',
        description='PID integral gain')

    kd_arg = DeclareLaunchArgument(
        'kd', default_value='0.005',
        description='PID derivative gain')

    sim_type = LaunchConfiguration('sim_type')
    kp       = LaunchConfiguration('kp')
    ki       = LaunchConfiguration('ki')
    kd       = LaunchConfiguration('kd')

    # ── Node 1: Trajectory Generator ─────────────────────────
    trajectory_node = Node(
        package='jetbot_control',
        executable='trajectory_node',
        name='trajectory_node',
        parameters=[{
            'scale_k': 1.5,
            'omega':   0.1,
            'dt':      0.01,
        }],
        output='screen',
    )

    # ── Node 2: Robot Plant (simulasi fisika) ─────────────────
    plant_node = Node(
        package='jetbot_control',
        executable='plant_node',
        name='plant_node',
        parameters=[{
            'x0':  0.0,
            'y0':  0.0,
            'th0': 0.0,
            'dt':  0.01,
        }],
        output='screen',
    )

    # ── Node 3: KBBC Controller (outer loop) ─────────────────
    kbbc_node = Node(
        package='jetbot_control',
        executable='kbbc_node',
        name='kbbc_node',
        parameters=[{
            'Kx':      0.5,
            'Ky':      3.0,
            'Ktheta':  0.5,
            'Kdirect': 0.3,
            'dt':      0.01,
        }],
        output='screen',
    )

    # ── Node 4: PID Controller (inner loop) ──────────────────
    pid_node = Node(
        package='jetbot_control',
        executable='pid_node',
        name='pid_node',
        parameters=[{
            'kp_R':     kp,
            'ki_R':     ki,
            'kd_R':     kd,
            'kp_L':     kp,
            'ki_L':     ki,
            'kd_L':     kd,
            'sim_type': sim_type,
            'dt':       0.01,
        }],
        output='screen',
    )

    # ── Node 5: Sensor Model (encoder + odometri) ─────────────
    sensor_node = Node(
        package='jetbot_control',
        executable='sensor_node',
        name='sensor_node',
        parameters=[{'dt': 0.01}],
        output='screen',
    )

    # ── Node 6: Logger CSV ────────────────────────────────────
    logger_node = Node(
        package='jetbot_control',
        executable='logger_node',
        name='logger_node',
        parameters=[{
            'debug_interval': 1.0,
            'dt':             0.01,
        }],
        output='screen',
    )

    # ── Node 7: LabVIEW Bridge (UDP) ──────────────────────────
    labview_bridge = Node(
        package='jetbot_control',
        executable='labview_bridge',
        name='labview_bridge',
        parameters=[{
            'listen_port': 5052,
            'send_port':   5053,
        }],
        output='screen',
    )

    return LaunchDescription([
        sim_type_arg, kp_arg, ki_arg, kd_arg,
        trajectory_node,
        plant_node,
        kbbc_node,
        pid_node,
        sensor_node,
        logger_node,
        labview_bridge,
    ])
