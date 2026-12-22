# Echte robot starten

![Systeemoverzicht P3-DX](../images/systeemoverzicht.svg)

De robot gebruikt de opbouw uit het [systeemoverzicht](./system_overview/README.md):
- **Raspberry Pi 5** op de robot: draait de micro-ROS agent, robot_state_publisher, de EKF en de lidar-driver (`robot.launch.py`).
- **micro-ROS board (ESP32-S3)**: via USB verbonden met de Pi (`/dev/ttyACM0`, micro-ROS over serieel).
- **RPLidar A1**: via USB verbonden met de Pi (`/dev/rplidar`).
- **Development computer (laptop)**: draait de status monitor, RViz, teleoperatie, SLAM en navigatie (`laptop.launch.py`). Verbonden met de Pi via de wifi-hotspot `p3dx1` of via ethernet.

Beide launch files staan in het package `p3dx_bringup`.

## Op de Raspberry Pi: `robot.launch.py`

Log in op de Raspberry Pi (bijvoorbeeld `ssh student@10.42.0.1` via de hotspot) en start:

```bash
# Raspberry Pi
ros2 launch p3dx_bringup robot.launch.py
```

Deze launch start:
- **micro_ros_agent**: de micro-ROS agent voor communicatie met het micro-ROS board via USB (serieel).
- **robot_state_publisher** (via `p3dx_description/description.launch.py`): laadt de robotbeschrijving (URDF) en publiceert de vaste transformaties.
- **ekf_filter_node** (robot_localization): sensorfusie voor de odometrie, publiceert `/odom` en `odom → base_footprint`.
- **lidar.launch.py**: de RPLidar A1-driver, zie [RPLidar](./rplidar/README.md).

### Argumenten

| Argument              | Standaard            | Beschrijving                                                   |
|-----------------------|----------------------|----------------------------------------------------------------|
| `micro_ros`           | `true`               | Start de micro-ROS agent                                       |
| `base_serial_port`    | `/dev/ttyACM0`       | Seriële poort van het micro-ROS board                          |
| `micro_ros_baudrate`  | `115200`             | Baudrate micro-ROS                                             |
| `micro_ros_verbosity` | `4`                  | Hoeveel de agent logt (0-6)                                    |
| `urdf`                | `<urdf pad>`         | Absoluut pad naar het URDF-bestand van de robot                |
| `odom_topic`          | `/odom`              | Uitvoertopic van de EKF                                        |
| `use_imu`             | `false`              | `true`: de EKF gebruikt ook de IMU (`/imu/data`, `ekf_w_imu.yaml`) |
| `lidar`               | `true`               | Start de RPLidar A1-driver                                     |
| `lidar_serial_port`   | `/dev/rplidar`       | Seriële poort van de RPLidar                                   |
| `lidar_yaw`           | `90`                 | Draaiing van de scan om de z-as in graden                      |
| `status_monitor`      | `false`              | Start de status monitor op de Pi (alleen als de Pi een scherm heeft) |

Voorbeeld met IMU en zonder lidar:

```bash
# Raspberry Pi
ros2 launch p3dx_bringup robot.launch.py use_imu:=true lidar:=false
```

### Controleren

Op de Pi of de laptop:

```bash
ros2 topic list
ros2 topic hz /odom/unfiltered   # odometrie van het board
ros2 topic hz /scan              # ca. 6-7 Hz
```

Verwacht onder andere: `/cmd_vel`, `/odom`, `/odom/unfiltered`, `/joint_states`, `/imu/data`, `/scan`, `/p3dx/status`, `/p3dx/reset`, `/tf`, `/tf_static` en `/robot_description`.

### Alleen de micro-ROS agent: `usb.launch.py`

Om alleen de verbinding met het micro-ROS board te testen (zonder URDF, EKF en lidar):

```bash
# Raspberry Pi
ros2 launch p3dx_bringup usb.launch.py
```

Dit start één agent op `/dev/ttyACM0` (115200 baud). Met `num_agents:=2` start ook een agent op `/dev/ttyACM1`. Gebruik dit niet tegelijk met `robot.launch.py`: beide openen dezelfde poort.

## Op de laptop: `laptop.launch.py`

```bash
# Laptop
ros2 launch p3dx_bringup laptop.launch.py
```

Standaard start dit de status monitor en RViz met het robotmodel. Met argumenten start je ook SLAM, navigatie of de joystick:

| Argument         | Standaard | Beschrijving                                                         |
|------------------|-----------|----------------------------------------------------------------------|
| `status_monitor` | `true`    | Start de status monitor                                               |
| `mode`           | `none`    | `none`: alleen RViz met robotmodel, `slam`: [kaart maken](./mapping.md), `navigation`: [navigeren](./navigation.md) |
| `rviz`           | `true`    | Start RViz                                                            |
| `map`            | (leeg)    | Kaart (`.yaml`) voor `mode:=navigation`; leeg = standaardkaart van `p3dx_navigation` |
| `joy`            | `false`   | Start de [joystick-teleop](./teleoperation.md)                       |
| `left_handed`    | `false`   | Linkshandige joystickconfiguratie                                     |
| `joy_connection` | `usb`     | `usb`: Esperanza USB-gamepad, `bluetooth`: PS4-controller             |
| `joy_dev`        | (leeg)    | Joystick-device, bv. `/dev/input/js1`; leeg = standaard voor `joy_connection` |

Voorbeelden:

```bash
# Laptop
ros2 launch p3dx_bringup laptop.launch.py mode:=slam joy:=true
ros2 launch p3dx_bringup laptop.launch.py mode:=navigation map:=$HOME/maps/lokaal.yaml
```

### Status monitor

De status monitor (`p3dx_utils`) luistert naar `/p3dx/status` en kan de robot resetten via `/p3dx/reset`. Los starten kan ook:

```bash
# Laptop
ros2 run p3dx_utils p3dx_status_monitor
```

![Status monitor](./../images/status_monitor.png)

Velden van `p3dx_interfaces/Status`:

| Veld | Betekenis |
|---|---|
| `motor_enable` | Motoren ingeschakeld (motor-enable op het bedieningspaneel) |
| `error` | Het board meldt een fout |
| `battery_voltage` | Accuspanning in volt (groen > 13 V, geel > 11,5 V, anders rood) |
| `bumpers.front`, `bumpers.rear` | Voor- of achterbumper ingedrukt |
| `wifi_rssi` | Overblijfsel van de wifi-variant, niet meer in gebruik |

Met **Reset Robot** stuur je `true` op `/p3dx/reset`.

## Opstartvolgorde op het display

::::{grid} 2

:::{grid-item-card}
![Display: Controller Started](./../images/started.jpg)
*Controller Started*: de firmware is opgestart.
:::
:::{grid-item-card}
![Display: Controller Ready](./../images/ready.jpg)
*Controller Ready*: de controller is klaar voor gebruik.
:::
::::

## Netwerk tussen laptop en Pi

De laptop is via de wifi-hotspot `p3dx1` van de Raspberry Pi (Pi op `10.42.0.1`, zie [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md)) of via ethernet (`192.168.2.43`) met de Pi verbonden.

:::{note}
De `ROS_DOMAIN_ID` op de Pi en de laptop moet `0` zijn, want de firmware van het micro-ROS board gebruikt domein 0. Zet dit in het `.bashrc`-bestand van beide computers:
```bash
echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
source ~/.bashrc
```

Als alles goed is ingesteld, ziet de laptop alle ROS topics van de Pi en het micro-ROS board. Zo niet, kijk bij [Problemen oplossen](./troubleshooting.md).
:::
