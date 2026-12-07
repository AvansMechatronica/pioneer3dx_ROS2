# Fysieke robot setup

![Systeemoverzicht P3-DX](../images/systeemoverzicht.svg)

De robot gebruikt de configuratie uit het [systeemoverzicht](./system_overview/README.md):
- **Raspberry Pi 5** op de robot: draait de micro-ROS agent, robot_state_publisher, de EKF en de lidar-driver.
- **Processorboard (ESP32-S3)**: via USB verbonden met de Pi (`/dev/ttyACM0`, micro-ROS over serieel).
- **RPLidar A1**: via USB verbonden met de Pi (`/dev/rplidar`).
- **Development computer (laptop)**: draait de status monitor, rviz2, teleoperatie, SLAM en navigatie. Verbonden met de Pi via de wifi-hotspot `p3dx1` of via ethernet.


## Starten van de robot (op de Raspberry Pi)


### Doel
- Start de micro-ROS agent (serieel via USB)
- Laadt de robotbeschrijving (URDF)
- Start de robot_localization EKF-module
- Start de RPLidar-driver (met `lidar:=true`)

### Startargumenten
| Argument              | Standaard            | Beschrijving                                |
|----------------------|----------------------|---------------------------------------------|
| `base_serial_port`    | `/dev/ttyACM0`       | Seriële poort basisstation                  |
| `micro_ros_baudrate`  | `115200`             | micro-ROS baudrate                          |
| `micro_ros_transport` | `udp4`               | micro-ROS transport, gebruik altijd `serial` |
| `urdf`                | `<urdf pad>`         | Absoluut pad naar URDF-bestand robot        |
| `odom_topic`          | `/odom`              | EKF uitvoerodometrie-onderwerp              |
| `status_monitor`      | `true`               | Start de statusmonitor-module, gebruik `false` op de Pi |
| `lidar`               | `false`              | Start de RPLidar A1-driver                  |
| `lidar_serial_port`   | `/dev/rplidar`       | Seriële poort van de RPLidar                |

### Gestarte modules/acties
- **micro_ros_agent**: Start de micro-ROS agent voor communicatie met het processorboard via USB (serieel).
- **robot_localization/ekf_node**: Voorziet sensorfusie voor odometrie.
- **description.launch.py**: Laadt de robotbeschrijving en publiceert de robotstatus.
- **lidar.launch.py**: Start de RPLidar A1-driver (alleen met `lidar:=true`), zie [RPLidar](./rplidar/README.md).

### Starten van de robot
Log in op de Raspberry Pi (bijvoorbeeld `ssh student@10.42.0.1` via de hotspot) en start:
```bash
ros2 launch p3dx_bringup bringup.launch.py base_serial_port:=/dev/ttyACM0 micro_ros_transport:=serial lidar:=true status_monitor:=false
```
:::{note}
Geef `micro_ros_transport:=serial` altijd mee: de standaardwaarde van de launch is nog `udp4`.
:::
### Statusmonitor (op de development computer)
Start de statusmonitor op de laptop:
```bash
ros2 run p3dx_utils p3dx_status_monitor
```
De statusmonitor-module geeft realtime feedback over de robotstatus, waaronder batterijspanning, verbindingsstatus en foutmeldingen. Dit is cruciaal voor het veilig en effectief bedienen van de robot, vooral tijdens teleoperatie of autonome taken.
![Image](./../images/status_monitor.png)


### Startup sequence op de echte Pioneer 3DX robot
::::{grid} 2

:::{grid-item-card} 
![Image](./../images/started.jpg)
:::
:::{grid-item-card}
![Image](./../images/ready.jpg)
:::
::::

## Development computer

De laptop is via de wifi-hotspot `p3dx1` van de Raspberry Pi (Pi op `10.42.0.1`, zie [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md)) of via ethernet (`192.168.2.43`) met de Pi verbonden. Op de laptop draaien de statusmonitor, rviz2, teleoperatie, SLAM en navigatie.

:::{note}
Zorg ervoor dat de `ROS_DOMAIN_ID` op de Pi en de laptop hetzelfde is: `0`. De firmware van het processorboard gebruikt ook domein 0. Stel dit in voordat je nodes start:
```bash
export ROS_DOMAIN_ID=0
```
Of zet het permanent in het `.bashrc`-bestand van beide computers:
```bash
echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
source ~/.bashrc
```

Als alles goed is ingesteld, ziet de laptop alle ROS topics van de Pi en het processorboard, en kun je de robot vanaf de laptop bewaken en besturen.
:::
