# RC Ackermann Autonomy (ROS 2 Jazzy · C++17 · Raspberry Pi 5 · Arduino Nano)

System percepcji i autonomicznej nawigacji dla pojazdu RC w skali 1:10 o kinematyce Ackermanna ($L = 0{,}26\text{ m}$), zrealizowany w ramach pracy magisterskiej na Akademii Górniczo-Hutniczej w Krakowie (*„System percepcji dla pojazdu RC z autonomiczną nawigacją”*).

Platforma działa bez fizycznych enkoderów kół — estymację pozycji realizuje fuzja odometrii laserowej (`rf2o_laser_odometry`) i jednostki inercyjnej Adafruit BNO085 w filtrze EKF (`robot_localization`) wspomagana mapowaniem `slam_toolbox`. System pozwala na bezpośrednie porównanie trzech algorytmów nawigacji na tym samym podwoziu:
1. **Nav2 A\*** — standardowy stos ROS 2 Nav2 (`NavfnPlanner` A\* + `RegulatedPurePursuitController`).
2. **Autorski B-Spline $C^2$ + adaptacyjny Pure Pursuit** — natywny węzeł C++17 (`Eigen3`) wygładzający ścieżkę A\* krzywą B-sklejaną z kontrolą mapy kosztów, tłumieniem żyroskopowym, limitem przyspieszenia bocznego oraz reaktywnym hamulcem `LiDAR E-Stop`.
3. **Autorski Hybrid A\* 3D z cofaniem** — natywny planista C++17 przeszukujący przestrzeń $(x, y, \theta)$ po sześciu fizycznie wykonalnych łukach Ackermanna (przód/tył) z dwukierunkowym regulatorem Pure Pursuit (pauza zmiany biegu *cusp* + kierunkowy `LiDAR E-Stop`).

![Architektura End-to-End](docs/architecture/arch_end_to_end.png)

---

## Struktura repozytorium

```text
rc-ackermann-autonomy/
├── ros2_ws/src/rc_autonomy/       # Natywny pakiet ROS 2 Jazzy (C++17, ament_cmake)
│   ├── src/
│   │   ├── bno085_imu_node.cpp        # Natywny sterownik C++17 I2C dla Adafruit BNO085 (50 Hz)
│   │   ├── bspline_trajectory_node.cpp # Wygładzanie trajektorii krzywymi B-sklejanymi C^2 (Eigen3)
│   │   ├── hybrid_astar_node.cpp      # Planista kinematyczny 3D (x,y,theta) Hybrid A* z cofaniem
│   │   ├── pure_pursuit_node.cpp      # Dwukierunkowy Regulated Pure Pursuit + LiDAR E-Stop
│   │   ├── twist_mux_node.cpp         # Arbitraż priorytetów: E-Stop (100) > Teleop (50) > Nav (10)
│   │   ├── serial_bridge_node.cpp     # Most USB-UART ASCII <v,delta> do Arduino Nano
│   │   └── nav_benchmark_logger.cpp   # Rejestrator 15-kolumnowej telemetrii CSV (20 Hz)
│   ├── third_party/sh2/               # Oficjalna biblioteka C99 CEVA SH-2 dla BNO08x
│   ├── config/                        # Parametry EKF, SLAM, Nav2, profile RViz2 oraz reguła udev
│   ├── launch/                        # Pliki startowe (sensory, SLAM+EKF, teleop, nawigacja)
│   ├── urdf/rc_car.urdf.xacro         # Model kinematyczny Ackermanna (L = 0,26 m) i drzewo TF2
│   └── scripts/                       # Teleop klawiatury, zapis mapy SLAM, wykresy CSV
├── firmware/receiver_autonomy/        # Wsadowy program Arduino Nano (UART, NRF24L01+, PWM, watchdog)
├── workstation/nixos/ros2-rpi.nix     # Deklaratywny moduł NixOS stacji bazowej (Podman + Distrobox)
└── docs/architecture/                 # Diagramy ideowe architektury systemu i algorytmów
```

---

## Platforma sprzętowa

| Podzespół | Model | Interfejs / rola |
| :--- | :--- | :--- |
| Komputer pokładowy | Raspberry Pi 5 (8 GB RAM) | Ubuntu 24.04 LTS ARM64, ROS 2 Jazzy |
| Skaner LiDAR 2D | D300 / LD19 | USB–UART CP2102 (`230400 bps`, `10 Hz`, `/dev/ldlidar`) |
| Jednostka IMU | Adafruit BNO085 | I2C `3,3 V` (`/dev/i2c-1`, `0x4A`, `50 Hz`, tryb 6-DoF) |
| Warstwa wykonawcza | Arduino Nano (ATmega328P) | USB–UART (`115200 bps`, `/dev/arduino_rc`), watchdog `500 ms` |
| Napęd i skręt | ESC Hobbywing 10BL120 G2 + BLDC D3548 + serwo SG-5010 | PWM `Timer1` (`D2`/`D3`), kompensacja strefy martwej ESC |
| Radio Fail-Safe | NRF24L01+ PA/LNA | SPI (`D9`/`D10`), sprzętowy przełącznik `MANUAL / AUTO` |

---

## Kompilacja i uruchomienie (Raspberry Pi 5)

### 1. Budowa pakietu ROS 2 (`rc_autonomy`)
```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select rc_autonomy --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 2. Reguła `udev` dla Arduino Nano
```bash
sudo cp ros2_ws/src/rc_autonomy/config/99-arduino-rc.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 3. Uruchomienie poszczególnych warstw
```bash
# 1) Sensory (URDF + LiDAR D300/LD19 + BNO085 IMU)
ros2 launch rc_autonomy bringup_sensors.launch.py

# 2) Odometria rf2o + fuzja EKF + mapowanie slam_toolbox
ros2 launch rc_autonomy slam_ekf.launch.py

# 3) Warstwa wykonawcza (twist_mux + most UART -> Arduino Nano)
ros2 launch rc_autonomy teleop_control.launch.py

# 4) Wybrany algorytm nawigacji (nav2 / custom [B-Spline] / hybrid [Hybrid A*])
ros2 launch rc_autonomy nav_compare.launch.py variant:=hybrid
```

### 4. Wgranie firmware na Arduino Nano
```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old firmware/receiver_autonomy
arduino-cli upload  -p /dev/arduino_rc --fqbn arduino:avr:nano:cpu=atmega328old firmware/receiver_autonomy
```

---

## Diagramy algorytmów

| B-Spline $C^2$ + Regulated Pure Pursuit | Hybrid A\* 3D z cofaniem |
| :---: | :---: |
| ![B-Spline](docs/architecture/arch_sw_p2_bspline.png) | ![Hybrid A*](docs/architecture/arch_sw_p3_hybrid.png) |

---

## Powiązane repozytoria
- Skrypty instalacyjne Raspberry Pi 5 (SSH, ROS 2, LiDAR, `systemd`): [`rem421/my-rpi-scripts`](https://github.com/rem421/my-rpi-scripts)
