# Panduan Penggunaan: Simulasi ROS 2 di Docker
## TA Motion Control — JetBot AI Waveshare

---

## STRUKTUR WORKSPACE

```
ta_jetbot_ws/
└── src/
    └── jetbot_control/
        ├── package.xml
        ├── setup.py
        ├── setup.cfg
        ├── resource/
        │   └── jetbot_control
        ├── launch/
        │   └── simulasi_full.launch.py
        └── jetbot_control/
            ├── __init__.py
            ├── trajectory_generator.py   ← modul (bukan node)
            ├── robot_plant.py            ← modul (bukan node)
            ├── kbbc_controller.py        ← modul (bukan node)
            ├── pid_controller.py         ← modul (bukan node)
            ├── sensor_model.py           ← modul (bukan node)
            ├── trajectory_node.py        ← ROS 2 node
            ├── plant_node.py             ← ROS 2 node
            ├── kbbc_node.py              ← ROS 2 node
            ├── pid_node.py               ← ROS 2 node
            ├── sensor_node.py            ← ROS 2 node
            ├── logger_node.py            ← ROS 2 node
            └── labview_bridge.py         ← ROS 2 node
```

---

## LANGKAH 1: SALIN FILE KE DOCKER

```powershell
# Di Windows PowerShell / Command Prompt:
# Salin seluruh folder jetbot_control ke dalam container Docker

docker cp path\to\jetbot_control\. NAMA_CONTAINER:/ta_jetbot_ws/src/jetbot_control/
```

Atau gunakan Docker volume mount di docker-compose:
```yaml
volumes:
  - ./jetbot_control:/ta_jetbot_ws/src/jetbot_control
```

---

## LANGKAH 2: BUILD PACKAGE DI DOCKER

```bash
# Masuk ke container:
docker exec -it NAMA_CONTAINER bash

# Di dalam container:
cd /ta_jetbot_ws
source /opt/ros/humble/install/setup.bash

# Install dependencies Python:
pip3 install numpy scipy

# Build package:
colcon build --packages-select jetbot_control --symlink-install

# Source hasil build:
source install/setup.bash

# Verifikasi:
ros2 pkg list | grep jetbot
# Harus muncul: jetbot_control
```

---

## LANGKAH 3: JALANKAN SIMULASI

### Mode KBBC Only:
```bash
ros2 launch jetbot_control simulasi_full.launch.py sim_type:=0
```

### Mode KBBC+PID (Kp=0.1, Ki=0.05, Kd=0.005):
```bash
ros2 launch jetbot_control simulasi_full.launch.py \
    sim_type:=1 kp:=0.1 ki:=0.05 kd:=0.005
```

---

## LANGKAH 4: MONITOR TOPICS

Di terminal lain (masuk container baru):
```bash
docker exec -it NAMA_CONTAINER bash
source /opt/ros/humble/install/setup.bash
source /ta_jetbot_ws/install/setup.bash

# Lihat semua topic aktif:
ros2 topic list

# Monitor posisi robot:
ros2 topic echo /robot_state

# Monitor error:
ros2 topic echo /error_state

# Monitor voltase motor:
ros2 topic echo /motor_voltage

# Cek frekuensi publish:
ros2 topic hz /robot_state
```

---

## LANGKAH 5: RESET DAN STOP

### Dari terminal (tanpa LabVIEW):
```bash
# RESET semua node:
ros2 topic pub /sim_control std_msgs/Int32 "data: 9" --once

# STOP semua node:
ros2 topic pub /sim_control std_msgs/Int32 "data: 99" --once

# Atau Ctrl+C di terminal launch
```

### Dari LabVIEW (UDP):
- Kirim byte ke port 5052 dengan format 8 x double big-endian
- Byte ke-6 (index 6): 9 = RESET, 99 = STOP
- Byte ke-7 (index 7): 0 = KBBC Only, 1 = KBBC+PID

---

## TOPOLOGI TOPIC (Alur Data)

```
trajectory_node
    │ /reference_state [xr,yr,thr,vr,wr,t]
    ▼
kbbc_node ◄── /robot_state [x,y,th,v,w]
    │ /error_state [ex,ey,eth,vr,wr]
    │ /wheel_cmd   [w_R_req, w_L_req]
    ▼
pid_node ◄── /wheel_speed_plant [omR,omL]  ← dari plant
         ◄── /labview_params               ← dari LabVIEW
    │ /motor_voltage [volt_L, volt_R]
    ▼
plant_node
    │ /robot_state      [x,y,th,v,w]
    │ /motor_state      [tauR,tauL,iR,iL,omR,omL]
    │ /wheel_speed_plant[omR,omL]
    ▼
sensor_node ◄── /motor_voltage
    │ /odom_est [xe,ye,the,ve,we,omRe,omLe,drift]
    ▼
logger_node ← semua topic → LOG_JETBOT_*.csv

labview_bridge ←UDP─ LabVIEW Windows
               ─UDP→ LabVIEW Windows
```

---

## TROUBLESHOOTING

### Error: "No module named rclpy"
```bash
source /opt/ros/humble/install/setup.bash
```

### Error: "Package 'jetbot_control' not found"
```bash
source /ta_jetbot_ws/install/setup.bash
# Atau rebuild:
colcon build --packages-select jetbot_control
```

### Error: "numpy version conflict"
```bash
pip3 install "numpy<1.20" --force-reinstall
```

### Node tidak muncul di ros2 node list:
```bash
# Cek apakah semua node jalan:
ros2 node list
# Harus ada: /trajectory_node /plant_node /kbbc_node
#            /pid_node /sensor_node /logger_node /labview_bridge
```

### UDP dari LabVIEW tidak sampai:
```bash
# Cek port Docker di-expose:
docker run -p 5052:5052/udp -p 5053:5053/udp ...
# Atau tambahkan di docker-compose:
ports:
  - "5052:5052/udp"
  - "5053:5053/udp"
```
