# Navigatie

Met [Nav2](https://docs.nav2.org/) laat je de robot zelfstandig naar een doel rijden op een bestaande kaart. Nav2 en RViz draaien op de laptop.

## 1. Start de robot

Start de simulatie of de echte robot, zoals beschreven bij [Kaart maken, stap 1](./mapping.md).

## 2. Start Nav2 met je kaart

Geef de kaart mee met `map:=` (het pad naar het `.yaml`-bestand). Opnieuw bouwen is dan niet nodig.

:::::{card}

::::{tab-set}

:::{tab-item} Simulatie
```bash
# Laptop
ros2 launch p3dx_navigation navigation.launch.py sim:=true
```
De doolhofkaart `maze` is de standaardkaart, dus `map:=` is hier niet nodig. Start eerst de simulatie (`ros2 launch p3dx_gazebo mazeworld.launch.py`), anders ontbreekt het `odom`-frame.
:::

:::{tab-item} Echte robot
```bash
# Laptop
ros2 launch p3dx_bringup laptop.launch.py mode:=navigation map:=$HOME/maps/<kaartnaam>.yaml
```
Hetzelfde zonder status monitor: `ros2 launch p3dx_navigation navigation.launch.py map:=$HOME/maps/<kaartnaam>.yaml`.
:::

::::

:::::

Zonder `map:=` laadt `navigation.launch.py` de kaart die in `MAP_NAME` in `p3dx_navigation/launch/navigation.launch.py` staat (standaard `maze`).

Argumenten van `p3dx_navigation/navigation.launch.py`:

| Argument | Standaard | Beschrijving |
|---|---|---|
| `sim` | `false` | `true` in simulatie (gebruikt de simulatietijd) |
| `rviz` | `true` | Start RViz |
| `map` | `maps/maze.yaml` | Pad naar de kaart (`.yaml`) |
| `initial_pose_x`, `initial_pose_y`, `initial_pose_yaw` | `0.5`, `0.0`, `0.0` | Beginpositie van de robot op de kaart |

## 3. Navigeren in RViz

1. Klopt de positie van de robot op de kaart niet, geef dan met **2D Pose Estimate** de juiste positie en richting aan.
2. Geef met **Nav2 Goal** (of **2D Goal Pose**) een doel. De robot plant een route en rijdt erheen.
