# Systeemoverzicht

![Systeemoverzicht P3-DX](../../images/systeemoverzicht.svg)

Het systeem bestaat uit drie rekeneenheden die samen één ROS 2 Jazzy-netwerk vormen.

## Development computer (laptop)

* Ubuntu 24.04 met ROS 2 Jazzy.
* Hierop draaien de grafische tools: `rviz2`, de status monitor (`p3dx_status_monitor`), teleoperatie (joystick of toetsenbord) en eventueel SLAM en Nav2.
* Deze onderdelen start je op de laptop met één launch file (zie [Echte robot starten](../real_robot_setup.md)):

  ```bash
  ros2 launch p3dx_bringup laptop.launch.py                  # status monitor + RViz
  ros2 launch p3dx_bringup laptop.launch.py mode:=slam       # + kaart maken
  ros2 launch p3dx_bringup laptop.launch.py mode:=navigation # + Nav2
  ```

* Verbinding met de robot via de Wi-Fi-hotspot `p3dx1` van de Raspberry Pi (Pi op `10.42.0.1`, zie [Raspberry Pi hotspot](../raspberry_pi_hotspot/README.md)) of via ethernet (`192.168.2.43`).
* ROS 2 communiceert via DDS. Laptop en Pi moeten dezelfde `ROS_DOMAIN_ID` gebruiken: `0`.

## Raspberry Pi 5

* Zit op de robot, Ubuntu 24.04 Server met ROS 2 Jazzy, workspace `~/p3dx_ws`.
* Wordt gestart met:

  ```bash
  ros2 launch p3dx_bringup robot.launch.py
  ```

* Deze launch start:
  * `micro_ros_agent`: de brug tussen het micro-ROS board (serieel, `/dev/ttyACM0`) en het ROS 2-netwerk.
  * `robot_state_publisher`: publiceert het robotmodel (URDF) en de vaste transformaties.
  * `ekf_filter_node` (robot_localization): maakt van `/odom/unfiltered` de gefilterde `/odom` en de transformatie `odom → base_footprint`. Met `use_imu:=true` gebruikt de EKF ook de IMU.
  * `rplidar_node`: de driver van de RPLidar A1, publiceert `/scan` (standaard aan, uitzetten met `lidar:=false`).
* De status monitor start niet op de Pi, die draait op de laptop.

## micro-ROS board (ESP32-S3)

Het eigen processorbord vervangt de originele controller. Het is via USB verbonden met de Pi (`/dev/ttyACM0`, micro-ROS over serieel, 115200 baud).

De firmware regelt lokaal (FreeRTOS-taken):

* **Motoren en encoders**: snelheidsregeling van de twee wielen op basis van `/cmd_vel`, en odometrie uit de encoders.
* **IMU (MPU6050)** via I²C. Publiceert `/imu/data` als de firmware met `-DINCLUDE_IMU` is gebouwd (staat aan in `platformio.ini`).
* **Statusdisplay 1.77" TFT (ST7735)** via SPI. Het display wordt door de firmware zelf aangestuurd en toont de status (verbinding, reset, motoren).
* **Bumpers, buzzer en motor-enable** via het originele P3-DX paneel.

| Richting | Topic | Type |
|---|---|---|
| Pi → board | `/cmd_vel` | `geometry_msgs/Twist` |
| Pi → board | `/p3dx/reset` | `std_msgs/Bool` |
| board → Pi | `/odom/unfiltered` | `nav_msgs/Odometry` |
| board → Pi | `/joint_states` | `sensor_msgs/JointState` |
| board → Pi | `/p3dx/status` | `p3dx_interfaces/Status` |
| board → Pi | `/imu/data` | `sensor_msgs/Imu` (met `-DINCLUDE_IMU`) |

:::{note}
De micro-ROS firmware gebruikt `ROS_DOMAIN_ID` 0. Gebruik dus op de Pi én de laptop `export ROS_DOMAIN_ID=0`.
:::

## RPLidar A1

De lidar hangt via USB rechtstreeks aan de Raspberry Pi (udev-symlink `/dev/rplidar`, 115200 baud) en wordt uitgelezen door `rplidar_node`. Zie [RPLidar](../rplidar/README.md).

## Afbeelding aanpassen

Het diagram staat in `documentation/images/systeemoverzicht.svg`. Dit is een gewone SVG die je met bijvoorbeeld Inkscape kunt bewerken.
