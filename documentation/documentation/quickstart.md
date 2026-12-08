# Snelstart

Deze checklist gaat ervan uit dat de laptop en de Raspberry Pi al geïnstalleerd zijn
(zie [Installatie development computer](./installation.md) en [Installatie Raspberry Pi](./raspberry_pi_installation.md)).
Bij elk commando staat waar het draait.

1. **Robot aanzetten.** Zet de P3-DX aan. Het display van het micro-ROS board toont eerst *Controller Started* en daarna *Controller Ready* (zie [Echte robot starten](./real_robot_setup.md)).
2. **Laptop verbinden.** Verbind de laptop met de wifi-hotspot `p3dx1` (of met hetzelfde ethernet-netwerk als de Pi).
3. **Robot starten (Raspberry Pi).** Log in op de Pi en start de robot:

   ```bash
   # Laptop
   ssh student@10.42.0.1
   # Raspberry Pi
   ros2 launch p3dx_bringup robot.launch.py
   ```

4. **Controleren (laptop).** In een nieuwe terminal op de laptop:

   ```bash
   # Laptop
   ros2 topic list
   ```

   Je ziet onder andere `/cmd_vel`, `/odom`, `/odom/unfiltered`, `/joint_states`, `/scan`, `/p3dx/status`, `/p3dx/reset` en `/tf`.
   Zie je deze topics niet, kijk dan bij [Problemen oplossen](./troubleshooting.md).
5. **Status monitor en RViz (laptop).**

   ```bash
   # Laptop
   ros2 launch p3dx_bringup laptop.launch.py
   ```

6. **Rijden (laptop).** Met het toetsenbord of een joystick, zie [Teleoperatie](./teleoperation.md):

   ```bash
   # Laptop
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```

7. **Verder.** [Een kaart maken](./mapping.md) en daarna [navigeren](./navigation.md).

:::{tip}
Zonder robot kun je alles eerst in de [simulatie](./simulation.md) proberen.
:::
