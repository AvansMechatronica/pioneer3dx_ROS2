# Veelgestelde vragen

**Wat draait waar?**
Op de Raspberry Pi: `robot.launch.py` (micro-ROS agent, robot_state_publisher, EKF, lidar). Op de laptop: `laptop.launch.py` (status monitor, RViz, SLAM/Nav2, joystick). Zie het [systeemoverzicht](./system_overview/README.md).

**Moet ik op de Pi en de laptop dezelfde workspace hebben?**
Ja, beide hebben de repository nodig (zelfde branch), omdat ze dezelfde berichten (`p3dx_interfaces`) en robotbeschrijving gebruiken.

**Kan SLAM of Nav2 ook op de Pi draaien?**
Ja, start dan `p3dx_navigation slam.launch.py rviz:=false` of `navigation.launch.py rviz:=false` op de Pi, en op de laptop alleen RViz (`ros2 launch p3dx_viz slam.launch.py` of `navigation.launch.py`).

**Waarom `ROS_DOMAIN_ID=0`?**
De firmware van het micro-ROS board gebruikt vast domein 0. Andere waarden op de Pi of laptop zorgen dat je het board niet ziet.

**Hoe gebruik ik de IMU?**
De firmware publiceert `/imu/data`. Start de robot met `use_imu:=true` om de IMU in de EKF te gebruiken.

**Kan ik micro-ROS via wifi gebruiken?**
Nee, sinds 2027 alleen via USB (serieel). Wifi is alleen nog de verbinding tussen laptop en Pi.

**Hoe test ik alleen de verbinding met het board?**
`ros2 launch p3dx_bringup usb.launch.py` op de Pi, daarna `ros2 topic list` (zie [Echte robot starten](./real_robot_setup.md)).
