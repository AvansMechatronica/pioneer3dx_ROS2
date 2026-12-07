# Inleiding

![p3dx](../images/p3dx_robot.jpeg)

Originele Pioneer P3DX robot

In deze documentatie wordt beschreven hoe een Pioneer 3DX robot (aangeduid als P3DX-robot), een ontwerp uit 2007, kan worden omgebouwd tot een robot die geschikt is om te besturen met het ROS2 jazzy systeem.
De basis is hiervoor een nieuw processorbord gebaseerd op een ESP32-S3-N16R8 processor 

De P3DX-robot heeft de volgende eigenschappen:
* Bestaand processorboard is vervangen door nieuw processorboard gebaseerd op een ESP32-S3-N16R8 processor
* 1.77" status display
* Beperkte functionaliteit van het bestaande controle paneel.
* Op de robot zit een Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy). Het processorboard communiceert met de Pi via micro-ROS over USB (serieel, `/dev/ttyACM0`); op de Pi draait de micro-ROS agent.
* De development computer (laptop) is via de wifi-hotspot `p3dx1` van de Pi of via ethernet verbonden met hetzelfde ROS 2-netwerk (`ROS_DOMAIN_ID=0`).
* Besturen met een z.g.n. cmd_vel topic (twist.geometry_msgs.msg)
* Op de robot zijn de volgende sensoren aanwezig:
    * Lidar (Slamtec RPLidar A1, via USB aangesloten op de Raspberry Pi), topic /scan
    * Imu (MPU6050 op het processorboard), topic /imu/data (optioneel, standaard uitgeschakeld in de firmware)
    * Odometer, topics /odom/unfiltered & /odom/filtered
    * Bumpers, topics /p3dx/status
* De robot kan worden gereset met het /p3dx/reset (bool) topic.
* Een grafische user interface (status monitor, draait op de development computer) is voor raadplegen status en resetten van de p3dx-robot 



![Pioneer 3DX mobiele](../images/p3dxWithLidarAndDisplay.jpg)


Gemodificeerde P3DX-robot met lidar en 1.77" status display.



Zie het [systeemoverzicht](./system_overview/README.md) voor hoe laptop, Raspberry Pi, processorboard en lidar met elkaar verbonden zijn.


![PCB](../images/real_pcb.jpg)
Nieuw processorboard gebaseerd op een ESP32-S3-N16R8 processor.


In deze documentatie worden de benodigde stappen, configuraties en voorbeeldcommando's beschreven om de robot in gebruik te nemen met ROS2 Jazzy.

Tevens wordt beschreven hoe een bestaande robot kan worden omgebouwd. Alle tekeningen en bijbehorende documentatie zijn beschikbaar in de [github repository](https://github.com/AvansMechatronica/pioneer3dx_ROS2).

:::{note}
Het processorboard is via USB met de Raspberry Pi verbonden en gebruikt micro-ROS over serieel. Voordat je de robot gebruikt, moet het processorboard geprogrammeerd zijn met de USB-firmware. Zie hiervoor de [firmware installatie instructies](./robot_migration.md) (sectie "Programmeren van de processor")
:::
