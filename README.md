# pioneer3dx_ROS2

ROS 2 Jazzy voor een omgebouwde Pioneer P3-DX robot. De originele controller is vervangen door een eigen processorbord met een ESP32-S3 (micro-ROS) en een Raspberry Pi 5 op de robot, met een Slamtec RPLidar A1. De repository bevat de ROS 2-packages, de firmware, het PCB-ontwerp en de 3D-modellen van de carriers.

## [Documentatie](https://avansmechatronica.github.io/pioneer3dx_ROS2/)

* [Snelstart](https://avansmechatronica.github.io/pioneer3dx_ROS2/2027/documentation/quickstart.html)
* Robot starten: `ros2 launch p3dx_bringup robot.launch.py` op de Raspberry Pi en `ros2 launch p3dx_bringup laptop.launch.py` op de laptop.

## Branches

Er is een branch per schooljaar (`2026`, `2027`, ...). De documentatie heeft per branch een eigen versie, te kiezen met het keuzemenu op de site. De oude `main` (2025) wordt niet meer bijgewerkt.

## Handleidingen in de repository

* [Raspberry Pi wifi-hotspot `p3dx1`](documentation/documentation/raspberry_pi_hotspot/README.md): de Pi zendt een eigen wifi-netwerk uit, zodat de laptop hetzelfde ROS 2-netwerk deelt als de robot.
* [RPLidar A1 (USB)](documentation/documentation/rplidar/README.md): driver, udev-regel voor `/dev/rplidar` en de lidar starten.

## Licentie

Documentatie: CC BY-NC-SA 4.0. Code: Apache 2.0. Zie [licentie](licence.md).
