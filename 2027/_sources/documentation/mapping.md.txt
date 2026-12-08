# Kaart maken (SLAM)

Met [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox) maak je een kaart van de omgeving. SLAM en RViz draaien op de laptop; de robot (of de simulatie) levert `/scan`, `/odom` en `/tf`.

## 1. Start de robot

:::::{card}

::::{tab-set}

:::{tab-item} Simulatie
Start een van de werelden uit [Simulatie](./simulation.md), bijvoorbeeld:
```bash
# Laptop
ros2 launch p3dx_gazebo mazeworld.launch.py
```
:::

:::{tab-item} Echte robot
Start de robot op de Raspberry Pi zoals beschreven in [Echte robot starten](./real_robot_setup.md):
```bash
# Raspberry Pi
ros2 launch p3dx_bringup robot.launch.py
```
:::

::::

:::::

## 2. Start SLAM Toolbox

:::::{card}

::::{tab-set}

:::{tab-item} Simulatie
```bash
# Laptop
ros2 launch p3dx_navigation slam.launch.py sim:=true
```
:::

:::{tab-item} Echte robot
```bash
# Laptop
ros2 launch p3dx_bringup laptop.launch.py mode:=slam
```
Dit start SLAM Toolbox, RViz en de status monitor. Hetzelfde zonder status monitor: `ros2 launch p3dx_navigation slam.launch.py`.
:::

::::

:::::

## 3. Rijd de robot rond

Bestuur de robot [handmatig](./teleoperation.md) totdat het hele werkgebied in de kaart staat. Rijd rustig, vooral bij het draaien. Als alternatief kun je met de `2D Goal Pose`-tool in RViz een doel geven tijdens het mappen, zie de [Nav2-tutorial](https://docs.nav2.org/tutorials/docs/navigation2_with_slam.html).

## 4. Sla de kaart op

Sla de kaart op terwijl SLAM nog draait, bijvoorbeeld in een eigen map `~/maps`:

```bash
# Laptop
mkdir -p ~/maps && cd ~/maps
ros2 run nav2_map_server map_saver_cli -f <kaartnaam> --ros-args -p save_map_timeout:=10000.0
```

Dit maakt `<kaartnaam>.yaml` en `<kaartnaam>.pgm`. Die gebruik je bij [Navigatie](./navigation.md).
