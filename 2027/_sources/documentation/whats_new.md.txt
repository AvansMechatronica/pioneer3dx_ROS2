# Wat is nieuw in 2027

De documentatie heeft een versie per schooljaar (keuzemenu linksonder). Deze versie (2027) hoort bij de volgende opbouw van de robot:

* **Raspberry Pi 5 op de robot.** De micro-ROS agent, robot_state_publisher, de EKF en de lidar-driver draaien op de Pi. De laptop draait alleen de grafische tools, SLAM en navigatie.
* **micro-ROS alleen nog via USB (serieel).** De wifi-variant van micro-ROS (udp4) is verwijderd. Het board hangt via `/dev/ttyACM0` aan de Pi.
* **Lidar op de Pi.** De Slamtec RPLidar A1 hangt met USB aan de Pi (`/dev/rplidar`). De LDS-08 en YD-T-mini op het processorbord worden niet meer gebruikt.
* **Wifi-hotspot.** De Pi zendt een eigen netwerk `p3dx1` uit, zie [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md).
* **Nieuwe launch files.** `robot.launch.py` op de Pi en `laptop.launch.py` op de laptop. `bringup.launch.py` en `wifi.launch.py` bestaan niet meer. `usb.launch.py` blijft als testlaunch voor alleen de micro-ROS agent.
* **IMU.** De firmware publiceert `/imu/data` (MPU6050). De EKF kan de IMU gebruiken met `use_imu:=true`.
* **Nieuwe carriers.** Een 3D-geprinte carrier met lidartoren, Pi-cover, power-cover en displayframe (`freecad/carrier_v12`).

Heb je een robot die nog volgens een oudere opbouw werkt, kies dan de bijbehorende versie van de documentatie.
