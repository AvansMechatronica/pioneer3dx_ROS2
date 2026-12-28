# Installatie Raspberry Pi

Deze pagina beschrijft de installatie van de Raspberry Pi 5 op de robot. Alle commando's draaien op de Pi, tenzij anders vermeld.

:::{tip}
Gebruik je de kant-en-klare image, volg dan [Raspberry Pi-image en robotnaam](./raspberry_pi_image.md). De stappen hieronder zijn voor een Pi die je zelf vanaf nul installeert.
:::

## 1. Besturingssysteem en ROS 2

* Installeer **Ubuntu 24.04 Server (64-bit)** voor de Raspberry Pi, bijvoorbeeld met de [Raspberry Pi Imager](https://www.raspberrypi.com/software/). Gebruikersnaam `student`, hostname `p3dx1`.
* Installeer **ROS 2 Jazzy** (`ros-jazzy-ros-base` is genoeg) volgens de [officiële handleiding](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), plus `python3-rosdep` en `python3-colcon-common-extensions`.

:::{warning}
Gebruik een voeding van 5V/5A. Met een zwakkere voeding meldt de Pi "power supply is not capable of supplying 5A" en kunnen wifi en USB-apparaten wegvallen.
:::

## 2. SSH-toegang en hotspot

Stel SSH in vanaf de laptop en installeer de wifi-hotspot `p3dx1`, zie [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md).

Via dezelfde SSH-verbinding kun je bestanden van en naar de Pi kopiëren, zie [Bestanden kopiëren met SFTP](./file_transfer.md).

## 3. Workspace

```bash
# Raspberry Pi
mkdir -p ~/p3dx_ws/src
cd ~/p3dx_ws/src
git clone -b 2027 https://github.com/AvansMechatronica/pioneer3dx_ROS2.git
touch pioneer3dx_ROS2/ESP32/COLCON_IGNORE   # firmware niet meebouwen met colcon
cd ~/p3dx_ws
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

:::{note}
`ESP32/COLCON_IGNORE` voorkomt dat colcon de PlatformIO-libraries van de firmware als ROS-packages probeert te bouwen. In de repository staat dit bestand al; het `touch`-commando is voor oudere checkouts.
:::

## 4. micro-ROS agent

De agent wordt gebouwd met `micro_ros_setup`, de officiële route:

```bash
# Raspberry Pi
source /opt/ros/jazzy/setup.bash
mkdir -p ~/uros_ws && cd ~/uros_ws
git clone -b jazzy https://github.com/micro-ROS/micro_ros_setup.git src/micro_ros_setup
rosdep update && rosdep install --from-paths src --ignore-src -y
colcon build
source install/local_setup.bash
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
```

Het script `install.bash` in de root van de repository doet hetzelfde.

## 5. Rechten op seriële poorten

De gebruiker moet in de groep `dialout` zitten om `/dev/ttyACM0` (micro-ROS board) te mogen openen:

```bash
# Raspberry Pi
sudo usermod -aG dialout student
```

Log daarna opnieuw in.

## 6. udev-regel voor de lidar

Zie [RPLidar, sectie udev-regel](./rplidar/README.md). Daarna heet de lidar altijd `/dev/rplidar`.

## 7. Omgeving in `.bashrc`

```bash
# Raspberry Pi
grep -qxF "source ~/uros_ws/install/local_setup.bash" ~/.bashrc || echo "source ~/uros_ws/install/local_setup.bash" >> ~/.bashrc
grep -qxF "source ~/p3dx_ws/install/setup.bash" ~/.bashrc || echo "source ~/p3dx_ws/install/setup.bash" >> ~/.bashrc
grep -qxF "export ROS_DOMAIN_ID=0" ~/.bashrc || echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
grep -qxF "export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET" ~/.bashrc || echo "export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET" >> ~/.bashrc
source ~/.bashrc
```

## 8. Tijdsynchronisatie

De Pi heeft geen RTC. Zonder internet loopt de klok verkeerd en dat geeft TF-fouten op de laptop. Installeer `chrony` op de Pi en de laptop, zie [Raspberry Pi hotspot, sectie 2](./raspberry_pi_hotspot/README.md).

## 9. Testen

```bash
# Raspberry Pi
ros2 launch p3dx_bringup robot.launch.py
```

Zie [Echte robot starten](./real_robot_setup.md) voor de argumenten en wat je moet zien.

## 10. OAK DepthAI-camera (optioneel)

Een OAK DepthAI-camera kan met USB op de Raspberry Pi worden aangesloten. De software hiervoor staat in een aparte repository. Volg voor installatie en gebruik de handleiding [Camera op een Raspberry Pi](https://avansmechatronica.github.io/my_depthai_ROS2/documentation/raspberry_pi.html) (my_depthai_ROS2).

:::{note}
Let bij gebruik op deze robot op het volgende:

* **`ROS_DOMAIN_ID`**: de camerahandleiding gebruikt `42` als voorbeeld. Houd op de Pi en de laptop `0` aan, want de firmware van het micro-ROS board gebruikt domein 0.
* **USB**: sluit de camera aan op een blauwe USB3-poort. Valt de camera weg, gebruik dan een USB-hub met eigen voeding of een Y-kabel.
* **Taakverdeling**: start de camera op de Pi met `mode:=camera` en RViz op de laptop met `mode:=rviz`.
* **Bandbreedte**: camerabeelden belasten de wifi-hotspot. Gebruik de gecomprimeerde beelden (standaard bij `mode:=camera`), verlaag de framerate, of verstuur alleen detecties met `detections_only:=true`.
:::

Voor de montage op de robot is er de beugel `OakBracket`, zie [Robot ombouwen](./robot_migration.md).
