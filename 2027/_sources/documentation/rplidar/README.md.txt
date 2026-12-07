# RPLidar A1 (USB) met ROS 2

Getest op: Ubuntu 24.04, ROS 2 Jazzy, Slamtec RPLidar A1 (firmware 1.29, hardware rev 7).

In deze configuratie hangt de RPLidar A1 met USB aan de Raspberry Pi, en niet aan de ESP32.
De driver `rplidar_ros` publiceert `sensor_msgs/LaserScan` op `/scan` in frame `laser_scan`.
`lidar.launch.py` publiceert daarnaast een statische transform `laser -> laser_scan`, die de scan standaard 90° draait (argument `yaw`).
Het frame `laser` is de lidar-link uit de URDF (`p3dx_description/urdf/p3dx.urdf.xacro`). De TF `base_link -> laser` komt van robot_state_publisher.

```
 [RPLidar A1] --USB (CP2102, 115200 baud)--> /dev/rplidar --> rplidar_node --> /scan (frame: laser_scan)

 TF: base_link --(URDF)--> laser --(lidar.launch.py, yaw)--> laser_scan
```

## 1. Driver installeren

```bash
sudo apt install ros-jazzy-rplidar-ros
```

`rplidar_ros` staat als dependency in `p3dx/package.xml`, dus `rosdep install --from-paths src --ignore-src -y` installeert de driver ook.

## 2. udev-regel installeren (vaste devicenaam `/dev/rplidar`)

Zonder udev-regel krijgt de lidar een wisselende naam (`/dev/ttyUSB0`, `/dev/ttyUSB1`, ...).
De regel `p3dx_bringup/config/udev/99-rplidar.rules` maakt de vaste symlink `/dev/rplidar` aan en geeft lees- en schrijfrechten.

Voer dit uit op de Raspberry Pi, vanuit de workspace:

```bash
sudo cp ~/pioneer_ws/src/pioneer3dx_ROS2/p3dx_bringup/config/udev/99-rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Controleer daarna of de symlink er is. Trek zo nodig eerst de USB-stekker eruit en steek hem er weer in:

```bash
ls -l /dev/rplidar
# lrwxrwxrwx 1 root root 7 ... /dev/rplidar -> ttyUSB0
```

:::{note}
De regel herkent de lidar aan de USB-serieelchip CP2102 (`10c4:ea60`).
Sommige ESP32-boards gebruiken dezelfde chip. Hangt er naast de lidar zo'n board aan `ttyUSB`, dan krijgen beide de naam `/dev/rplidar`.
Koppel de regel in dat geval aan de USB-poort: zoek de poort op met `udevadm info -a /dev/ttyUSB0 | grep KERNELS` en voeg bijvoorbeeld `KERNELS=="1-1"` toe aan de regel.
De ESP32 van de P3-DX komt op `ttyACM` binnen en geeft dus geen conflict.
:::

## 3. Lidar starten

Alleen de lidar:

```bash
ros2 launch p3dx_bringup lidar.launch.py
```

De USB micro-ROS agent en de lidar samen starten:

```bash
ros2 launch p3dx_bringup p3dx_robot.launch.py
```

Dit start dezelfde agent(s) als `usb.launch.py` (standaard één op `/dev/ttyACM0`)
en de lidar op `/dev/rplidar`. De argumenten van beide launchbestanden blijven
beschikbaar, bijvoorbeeld `num_agents:=2 serial_port:=/dev/ttyUSB0`. Deze
combinatie start geen robotbeschrijving of EKF.

Of samen met de rest van de robot:

```bash
ros2 launch p3dx_bringup bringup.launch.py lidar:=true
```

Argumenten van `lidar.launch.py`:

| Argument           | Standaard      | Omschrijving                                              |
|--------------------|----------------|-----------------------------------------------------------|
| `serial_port`      | `/dev/rplidar` | Seriële poort, bijv. `/dev/ttyUSB0` zonder udev-regel     |
| `serial_baudrate`  | `115200`       | Baudrate (A1/A2)                                          |
| `frame_id`         | `laser`        | Parent-frame, moet overeenkomen met de lidar-link in de URDF |
| `scan_frame_id`    | `laser_scan`   | Frame van de gepubliceerde scan (child van `frame_id`)    |
| `yaw`              | `90`           | Draaiing van de scan om de z-as in graden (linksom positief) |
| `inverted`         | `false`        | `true` als de lidar ondersteboven gemonteerd is           |
| `angle_compensate` | `true`         | Vast aantal meetpunten per scan                           |
| `scan_mode`        | (leeg)         | Leeg = standaard van de lidar (A1: Standard, Express, Boost) |
| `scan_topic`       | `/scan`        | Topic voor de LaserScan                                   |

In `bringup.launch.py` zet `lidar:=true` de lidar aan (standaard `false`). Met `lidar_serial_port:=...` kies je een andere poort, en met `lidar_yaw:=...` een andere draaiing.

## 4. Controleren

```bash
ros2 topic hz /scan                          # ca. 6-7 Hz bij de A1
ros2 topic echo --once /scan --field header  # frame_id: laser_scan
ros2 run tf2_ros tf2_echo laser laser_scan     # RPY (degree) [0, 0, 90]
```

Kijk in RViz (Fixed Frame `base_link`, display LaserScan op `/scan`) of de voorkant van de scan overeenkomt met de voorkant van de robot.
Klopt de richting niet, pas dan de draaiing aan bij het starten, bijvoorbeeld `ros2 launch p3dx_bringup lidar.launch.py yaw:=-90` (of `yaw:=0`, `yaw:=180`).
Let op: de URDF draait de lidar-link zelf ook al 90° (`rpy="0 0 ${pi/2}"`), en die draaiing telt op bij `yaw`.

## Problemen

- **`cannot bind to the specified serial port`**: de poort bestaat niet, of je hebt geen rechten. Controleer `ls -l /dev/rplidar /dev/ttyUSB*` en of de udev-regel geïnstalleerd is. Zonder regel moet de gebruiker in de groep `dialout` zitten (`sudo usermod -aG dialout $USER`, daarna opnieuw inloggen).
- **Geen `/dev/rplidar`**: controleer met `lsusb` of `10c4:ea60 Silicon Labs CP210x` zichtbaar is, en draai `sudo udevadm trigger` opnieuw.
- **De motor draait, maar er komt geen data**: controleer of de baudrate 115200 is.
