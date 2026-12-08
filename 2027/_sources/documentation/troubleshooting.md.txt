# Problemen oplossen

## Laptop ziet geen topics van de robot

* **Verschillende `ROS_DOMAIN_ID`**: controleer op de Pi en de laptop `echo $ROS_DOMAIN_ID`. Beide moeten `0` zijn, net als de firmware.
* **Discovery-bereik**: `ROS_AUTOMATIC_DISCOVERY_RANGE` mag niet `LOCALHOST` zijn. Zet `export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` op beide.
* **Firewall op de laptop**: `sudo ufw allow from 10.42.0.0/24`.
* **Multicast**: test met `ros2 multicast receive` (laptop) en `ros2 multicast send` (Pi).
* **Twee netwerken op de laptop**: zie [Raspberry Pi hotspot, sectie 2](./raspberry_pi_hotspot/README.md).
* **Vastgelopen daemon**: `ros2 daemon stop` en daarna opnieuw `ros2 topic list`.

## Geen topics van het micro-ROS board

* **Geen `/dev/ttyACM0`**: controleer met `ls -l /dev/ttyACM*` en `lsusb` of het board gezien wordt. Gebruik een USB-datakabel (geen laadkabel) op de USB-poort van de DevKitC met het opschrift **USB** (native USB, niet **UART**).
* **Geen rechten**: `Permission denied` op `/dev/ttyACM0` betekent dat de gebruiker niet in de groep `dialout` zit: `sudo usermod -aG dialout $USER`, daarna opnieuw inloggen.
* **Poort bezet**: maar één agent kan de poort openen. Stop `usb.launch.py` of een losse agent als `robot.launch.py` draait.
* **Board opnieuw starten**: druk op **Reset Robot** in de status monitor, of op de reset-knop van de ESP32.

## Lidar

Zie [RPLidar, sectie Problemen](./rplidar/README.md). Klopt de richting van de scan niet, pas dan `lidar_yaw` aan.

## TF-fouten of "message too old"

De klokken van de Pi en de laptop lopen niet gelijk. De Pi heeft geen RTC. Installeer `chrony`, zie [Raspberry Pi hotspot, sectie 2](./raspberry_pi_hotspot/README.md).

## Wifi-hotspot `p3dx1` niet zichtbaar

Meestal draait er een tweede NetworkManager als snap. Oplossing: `sudo snap disable network-manager` en daarna `sudo nmcli con up p3dx1-hotspot`. Zie de tabel in [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md).

## Pi valt uit of USB-apparaten verdwijnen

De voeding is te zwak. De Pi 5 heeft een 5V/5A-voeding nodig; de melding "power supply is not capable of supplying 5A" wijst hierop.

## `colcon build` faalt op de Pi

* Fouten in libraries onder `ESP32/`: maak `ESP32/COLCON_IGNORE` aan (zie [Installatie Raspberry Pi](./raspberry_pi_installation.md)).
* `rosdep` kan `joy-linux` niet vinden: gebruik een recente checkout, daar staat in `p3dx/package.xml` de juiste naam `joy_linux`.

## Robot rijdt niet

* Staat motor-enable aan? Zie `motor_enable` in de status monitor.
* Bij de joystick: houd de enable-knop (RB, of LB linkshandig) ingedrukt. Zie [Teleoperatie](./teleoperation.md).
* Komt er iets op `/cmd_vel`? `ros2 topic echo /cmd_vel`.
* Is een bumper ingedrukt? Zie `bumpers` in de status monitor.
