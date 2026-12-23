# Robot ombouwen

:::{note}
Deze bijlage is bedoeld voor docenten en bouwers die een originele P3-DX ombouwen. Voor het gebruik van een omgebouwde robot is dit niet nodig.
:::

Om de Pioneer 3DX geschikt te maken voor de ROS2 migratie, zijn er een aantal aanpassingen nodig. Deze aanpassingen zijn onderverdeeld in verschillende categorieën, zoals de bouw van het processorbord, het programmeren van de processor, het inbouwen van het processorbord, de modificatie van de bumpers en het testen van de migratie.

Uit de Pioneer 3DX robot wordt het oude processorbord verwijderd en vervangen door een nieuw processorbord dat is ontworpen om een ESP32-S3 device te integreren. De bumpers van de robot en het bedieningspaneel blijven behouden en worden opnieuw aangesloten op het nieuwe processorbord.

Op de robot komen daarnaast een Raspberry Pi 5 en een Slamtec RPLidar A1, die met USB op de Pi is aangesloten (zie "Raspberry Pi op de robot" hieronder en [RPLidar](./rplidar/README.md)).

## Bouw van het processorbord
In de directory `kiCad` van de Pioneer 3DX repository is het ontwerp van het processorbord te vinden. Dit bord zal worden gebruikt om de ESP32-S3 device te integreren in de Pioneer 3DX en zal ook de nodige componenten bevatten voor de communicatie en voeding van de processor.

:::{note}
Je kunt het processorboard zelf laten produceren bij een PCB fabrikant zoals b.v. JLCPCB of PCBWay.
De eigendomsrechten van het ontwerp van het processorbord liggen bij Gerard Harkema/Avans Hogeschool. Het is niet toegestaan om het ontwerp te gebruiken voor commerciële doeleinden zonder toestemming van Gerard Harkema/Avans Hogeschool. Tevens dienen bij productie van het processorbord de volgende voorwaarden in acht te worden genomen:
* Het ontwerp van het processorbord mag alleen worden gebruikt voor educatieve doeleinden en niet voor commerciële doeleinden.
* Het ontwerp van het processorbord mag niet worden aangepast of gewijzigd zonder toestemming van Gerard Harkema/Avans Hogeschool.
* Bij productie van het processorbord dient de bronvermelding "Ontwerp van het processorbord is eigendom van Gerard Harkema/Avans Hogeschool" te worden opgenomen in de documentatie van het product.
:::

### Schema
Het schema van de nieuwe processorbord:
[Processorboard schema](./schematic.pdf)

### PCB
![Image](../images/pcb-render.png)


![image](../images/pcb-layout.png)
PCB Layout van het processorbord. De componenten zijn als volgt:
| Id | Designator | Quantity | Designation |
|---|---|---|---|
| 1 | C1,C2 | 2 | 100nF |
| 2 | U2 | 1 | TXS0108EPW |
| 3 | U4 | 1 | 1.77" TFT Display |
| 4 | R6,R5,R1,R4 | 4 | DO NOT PLACE |
| 5 | J5 | 1 | Conn_01x03_Pin |
| 6 | J4 | 1 | Conn_01x16_Pin |
| 7 | CP2,CP1 | 2 | 100uF/10V |
| 8 | J2 | 1 | Conn_01x26_Pin |
| 9 | U3 | 1 | ESP32-S3-DevKitC |
| 10 | J3,J1 | 2 | Conn_01x10_Pin |
| 11 | J6 | 1 | Conn_01x05_Pin |
| 12 | R2,R3 | 2 | 100k |
| 13 | U1 | 1 | MPU6050 |

:::{warning}
Gebruik alleen een originele ESP32-S3-DevKitC van Espressif. Er zijn veel namaak ESP32-S3 boards op de markt die mogelijk niet correct functioneren.
:::

## Programmeren van de processor
In de directory ` ESP32/ros_controller` van de Pioneer 3DX repository is de code te vinden die op de ESP32-S3 device moet worden geprogrammeerd. Deze code is verantwoordelijk voor het aansturen van de robot en het communiceren met de ROS2 nodes. Je kunt deze code uploaden naar de ESP32-S3 met Visual Studio Code en de PlatformIO extension. 


Selecteer in Visual Studio Code de `esp32-s3-wroom-usb` environment. Het processorboard communiceert via USB (micro-ROS over serieel) met de Raspberry Pi.

**Upload firmware**

Sluit de ESP32-S3-DevKitC met een USB-datakabel aan op de computer waarop PlatformIO staat (meestal de laptop). Gebruik de poort met het opschrift **USB** (native USB, niet **UART**). Upload daarna de firmware:
```bash
cd ESP32/ros_controller
pio run --target upload -e esp32-s3-wroom-usb
```

**Build-opties**

De opties staan in de `build_flags` van `ESP32/ros_controller/platformio.ini`. Pas ze daar aan; de belangrijkste:

| Vlag | Standaard | Betekenis |
|---|---|---|
| `-DARDUINO_USB_MODE=1`, `-DARDUINO_USB_CDC_ON_BOOT=1` | aan | Native USB CDC voor micro-ROS over serieel. Niet wijzigen. |
| `-DMULTIPLE_PUBLISH_EXECUTORS` | aan | Meerdere executors voor de publishers |
| `-DHANDLE_BUMPERS` | aan | Bumpers uitlezen |
| `-DINCLUDE_IMU` | aan | IMU (MPU6050, I²C SDA 36 / SCL 37), publiceert `/imu/data` |
| `-DINCLUDE_LIDAR` | uit | Lidar op het processorbord (oude LDS-08 / YD-T-mini). Laat uit: de RPLidar hangt aan de Pi. |
| `-DDEBUG`, `-DDEBUG_MOTOR_CONTROLLER`, `-DDEBUG_IMU`, ... | uit | Extra debuguitvoer |

`board_microros_transport = serial` zorgt dat micro-ROS via USB loopt.

:::{important}
Staat `INCLUDE_LIDAR` aan zonder lidar op het processorbord, dan blijft de firmware bij het opstarten wachten op "Lidar Wait for sync".
:::

**Controleren**

Sluit het board aan op de Raspberry Pi, start `ros2 launch p3dx_bringup usb.launch.py` op de Pi en controleer op de Pi of laptop met `ros2 topic list` of `/odom/unfiltered`, `/joint_states`, `/p3dx/status` en `/imu/data` verschijnen.

Voor het testen van losse onderdelen (encoders, motoren, regelaar, IMU) staan testprogramma's in `ESP32/device_tests/`.

## Inbouwen van het processorbord
:::{danger}
Verwijder de batterij uit de robot voordat je begint met het inbouwen van het processorbord. Dit is belangrijk om schade aan de componenten te voorkomen en om veilig te kunnen werken aan de robot.
:::

Verwijder het oude processorbord uit de Pioneer 3DX robot en installeer het nieuwe processorbord. Gebruik hiervoor de verderop beschreven carrier.
* Sluit de motordriver-board aan op de J2 connector van het processorbord.
* Sluit de front-bumpers aan op de J3 connector van het processorbord.
* Sluit de rear-bumpers aan op de J1 connector van het processorbord.
* Sluit het digital display aan op de U4 connector van het processorbord (gebruik hiervoor bandkabel).
* De J6 (lidar) connector van het processorbord blijft leeg: de RPLidar A1 wordt met USB op de Raspberry Pi aangesloten (zie [RPLidar](./rplidar/README.md)).
* Sluit de voeding van het motordriver-board aan op de J5 connector van het processorbord.
    * Verwijder de gele draad van de voeding uit het motordriver-board.
    * Let op dat de bedrading van de voeding correct is.
* Sluit het bedieningspaneel aan op de J4 connector van het processorbord.

## Voorbeeld van de bedrading
In de volgende afbeeldingen is te zien hoe het processorbord is ingebouwd in de Pioneer 3DX robot en hoe de verschillende componenten zijn aangesloten.
![image](../images/ESP32_board.jpg)

## Modificatie van de bumpers
Origineel zijn de bumpers van de Pioneer 3DX robot geconfigureerd in een wired active-high `AND` configuratie. Voor de ROS2 migratie is het nodig om deze te modificeren naar een active-low `AND` configuratie.

* Verwijder de 4 schroeven net boven de bumpers. Hierdoor komt de beschermingskap aan de onderkant van de robot los. 
![image](../images/bumper_screw.jpg)

* Draai de robot op zijn kop en onderstaande aansluitingen worden zichtbaar.
![image](../images/bumper_down.jpg)

* Verplaats de draden van iedere micro-switch de `NC`-aansluiting naar de `NO`-aansluiting. Hierdoor worden de bumpers geconfigureerd in een active-low configuratie.
Laat de `COM`-aansluiting ongemoeid.

::::{grid} 1 1 2 2
 :gutter: 2

:::{grid-item-card} 
![image](../images/bumper_switch_before.jpg)
Voor modificatie
:::
:::{grid-item-card}
![image](../images/bumper_switch_after.jpg)
Na modificatie
:::
::::

* Monteer de beschermingskap weer terug op de robot en draai de 4 schroeven weer vast.

* Herhaal bovenstaande stappen voor zowel de front-bumpers als de rear-bumpers.


## Lidar configuraties
In de standaardconfiguratie wordt een Slamtec RPLidar A1 gebruikt die via USB op de Raspberry Pi is aangesloten. Zie [RPLidar](./rplidar/README.md).

:::{note}
De onderstaande lidars (LDS-08 en YD-T-mini) op de J6 connector van het processorbord worden niet meer gebruikt in de standaardconfiguratie. De informatie blijft hier staan als referentie.
:::

Voordat je de lidar aan kun sluiten dien je de draden van de lidar te verlengen zodat deze bij de J6 connector van het processorbord kunnen worden aangesloten. Gebruik voor de verleng draden dezelfde kleur codering als de originele draden van de lidar om verwarring te voorkomen. Sluit vervolgens de verlengde draden aan op de J6 connector van het processorbord volgens schema.

:::::{card} 


::::{tab-set}

:::{tab-item} LDS-08 lidar
![image](../images/lidar_lds08.jpg)

| J6 connector pin | Signaal | kleur
|---|---|---|
| 1 | VCC | Rood |
| 2 | TX | Geel |
| 3 | RX | NC |
| 4 | GND | Blauw |
| 5 | Motor | Groen |
:::

:::{tab-item} YD-T-mini lidar
![image](../images/lidar_yd_t_mini.jpg)

| J6 connector pin | Signaal | kleur
|---|---|---|
| 1 | VCC | Rood |
| 2 | TX | Groen |
| 3 | RX | Geel |
| 4 | GND | Zwart |
| 5 | Motor | NC |

:::

::::

:::::

## Raspberry Pi op de robot

* De Raspberry Pi 5 wordt in de carrier gemonteerd (zie hieronder, `PiCover`).
* Voeding: gebruik een 5V/5A-voeding voor de Pi.

:::{warning}
Met een zwakkere voeding meldt de Pi "power supply is not capable of supplying 5A" en kunnen wifi en USB-apparaten (micro-ROS board, lidar) wegvallen.
:::

* Sluit het micro-ROS board met USB aan op de Pi. Het board verschijnt als `/dev/ttyACM0`.
* Sluit de RPLidar A1 met USB aan op de Pi. Met de udev-regel verschijnt de lidar als `/dev/rplidar`.
* Installatie van de software: zie [Installatie Raspberry Pi](./raspberry_pi_installation.md).

## Carriers
De carriers zijn ontworpen in FreeCAD en staan in de map `freecad` van de repository. De huidige versie staat in `freecad/carrier_v12`, met per onderdeel een `.step`- en `.stl`-bestand om te 3D-printen:

| Onderdeel | Functie |
|---|---|
| `Carrier` | Basisplaat in de robot |
| `LidarTower` | Toren voor de RPLidar A1 |
| `PiCover` | Montage en afdekking van de Raspberry Pi |
| `PowerCover` | Afdekking van de voeding |
| `DisplayFrame` | Frame voor het 1.77"-display |
| `OakBracket` | Beugel voor een OAK-camera (optioneel), zie [Installatie Raspberry Pi, sectie 10](./raspberry_pi_installation.md) |

Het FreeCAD-model wordt gegenereerd met de macro `p3dx_carrier.FCMacro`.

::::{grid} 1 1 2 2
 :gutter: 2

:::{grid-item-card}
![Carrier v12, samenstelling](../images/carrier-v12-assembly.png)
Samenstelling
:::
:::{grid-item-card}
![Carrier v12, onderdelen](../images/carrier-v12-parts.png)
Onderdelen
:::
::::

De carrier voor het processorbord staat in `freecad/p3dxControllerCarrier.FCStd`:

![Carrier processorbord](../images/pcb-carrier.png)

Oudere carriers (voor de LDS-08 en YD-T-mini lidar en de eerste Pi-voedingscarrier) staan in `freecad/Old`.

## Testen van de migratie
Controleer of alle componenten correct zijn aangesloten en of de firmware correct is geüpload naar de ESP32-S3 device. Plaats de batterij terug in de robot en zet de robot aan. Controleer of de robot correct functioneert door de berichten op het display te bekijken.

Start vervolgens de ROS2 nodes op en controleer of de robot correct communiceert met de ROS2 nodes.
Zie [Fysieke robot setup](real_robot_setup.md) voor meer informatie over het starten van de ROS2 nodes en het controleren van de robotstatus.