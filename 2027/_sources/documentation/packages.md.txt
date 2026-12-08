# ROS-packages

Overzicht van de mappen en ROS 2-packages in de repository.

| Package / map | Inhoud |
|---|---|
| `p3dx` | Metapackage met de gezamenlijke dependencies (Gazebo, Nav2, SLAM Toolbox, rplidar_ros, joy_linux, ...). |
| `p3dx_base` | Configuratie van de EKF: `config/ekf.yaml` (alleen wielodometrie) en `config/ekf_w_imu.yaml` (met IMU). |
| `p3dx_bringup` | Launch files om de robot te starten: `robot.launch.py` (Pi), `laptop.launch.py` (laptop), `lidar.launch.py`, `usb.launch.py` (test, alleen micro-ROS agent), `joy_teleop.launch.py`; joystickconfiguratie en de udev-regel voor de lidar. |
| `p3dx_description` | Robotmodel (URDF/xacro) en `description.launch.py` (robot_state_publisher). |
| `p3dx_gazebo` | Gazebo-werelden: `mazeworld.launch.py`, `depotworld.launch.py`, `warehouseworld.launch.py`. |
| `p3dx_navigation` | SLAM (`slam.launch.py`) en Nav2 (`navigation.launch.py`), configuratie, kaarten in `maps/` en voorbeeldscripts (`demo1.py`, `demo2.py`, `drive_circle.py`). |
| `p3dx_viz` | RViz-configuraties en launches: `robot_model.launch.py`, `slam.launch.py`, `navigation.launch.py`. |
| `p3dx_utils` | Status monitor (`ros2 run p3dx_utils p3dx_status_monitor`). |
| `p3dx_interfaces` | Eigen berichten: `Status.msg` en `Bumpers.msg`. |
| `p3dx_create_control` | ros2_control-configuratie voor de simulatie. |
| `ESP32/ros_controller` | Firmware van het micro-ROS board (PlatformIO). |
| `ESP32/device_tests` | Losse testprogramma's voor het board: encoders, motoren, snelheidsregelaar, IMU en de oude lidars. Handig bij het zoeken naar hardwarefouten. |
| `kiCad` | Ontwerp van het processorbord. |
| `freecad` | 3D-modellen van de carriers. |
| `p3dx_manual` | Originele handleiding van de Pioneer P3-DX. |
| `reference` | Referentiemateriaal. |

## RViz met alleen het robotmodel

Draait de robot (of de simulatie), dan toon je het robotmodel op de laptop met:

```bash
# Laptop
ros2 launch p3dx_viz robot_model.launch.py
```

`laptop.launch.py` doet dit standaard ook.
