# Inleiding

![Originele Pioneer P3-DX robot](../images/p3dx_robot.jpeg)

Originele Pioneer P3-DX robot

In deze documentatie wordt beschreven hoe je een Pioneer P3-DX robot (verder: P3-DX), een ontwerp uit 2007, gebruikt met ROS 2 Jazzy.
De originele controller is vervangen door een eigen processorbord met een ESP32-S3-N16R8 (het micro-ROS board) en een Raspberry Pi 5 op de robot.

Eigenschappen van de omgebouwde P3-DX:
* Eigen processorbord (micro-ROS board) met een ESP32-S3-N16R8. Dit bord regelt de motoren, leest de encoders, de IMU en de bumpers, en stuurt het statusdisplay aan.
* 1.77" statusdisplay.
* Beperkte functionaliteit van het bestaande bedieningspaneel.
* Een Raspberry Pi 5 op de robot (Ubuntu 24.04 Server, ROS 2 Jazzy). Het micro-ROS board is via USB met de Pi verbonden (micro-ROS over serieel, `/dev/ttyACM0`). Op de Pi draait de micro-ROS agent.
* De development computer (laptop) is via de wifi-hotspot `p3dx1` van de Pi of via ethernet verbonden met hetzelfde ROS 2-netwerk (`ROS_DOMAIN_ID=0`).
* Besturen via het topic `/cmd_vel` (`geometry_msgs/Twist`).
* Sensoren en topics:
    * Lidar: Slamtec RPLidar A1, via USB op de Raspberry Pi, topic `/scan`.
    * IMU: MPU6050 op het processorbord, topic `/imu/data`. De firmware publiceert dit standaard (`-DINCLUDE_IMU`); de EKF gebruikt de IMU alleen met `use_imu:=true`.
    * Odometrie: `/odom/unfiltered` (wielodometrie van het board) en `/odom` (gefilterd door de EKF op de Pi).
    * Bumpers, accuspanning en motorstatus: topic `/p3dx/status`.
* De robot kan worden gereset via het topic `/p3dx/reset` (`std_msgs/Bool`).
* Een grafische status monitor op de laptop toont de status en kan de robot resetten.

![Omgebouwde P3-DX met lidar en statusdisplay](../images/p3dxWithLidarAndDisplay.jpg)

Omgebouwde P3-DX met lidar en 1.77" statusdisplay.

Zie het [systeemoverzicht](./system_overview/README.md) voor hoe laptop, Raspberry Pi, micro-ROS board en lidar met elkaar verbonden zijn, en de [snelstart](./quickstart.md) om de robot direct te gebruiken.

![Nieuw processorbord](../images/real_pcb.jpg)

Nieuw processorbord (micro-ROS board) met een ESP32-S3-N16R8.

Alle tekeningen en bijbehorende bestanden staan in de [GitHub-repository](https://github.com/AvansMechatronica/pioneer3dx_ROS2). Hoe je een originele P3-DX ombouwt, staat in de bijlage [Robot ombouwen](./robot_migration.md).

:::{note}
Het micro-ROS board moet geprogrammeerd zijn met de USB-firmware voordat je de robot gebruikt. Zie [Robot ombouwen, sectie "Programmeren van de processor"](./robot_migration.md).
:::
