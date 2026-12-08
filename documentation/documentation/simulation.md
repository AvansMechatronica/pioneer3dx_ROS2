# Simulatie

Er zijn een aantal werelden beschikbaar om de P3-DX in Gazebo te laten rondrijden. Alles draait op de laptop.

:::{important}
Geef bij SLAM en navigatie in simulatie altijd `sim:=true` mee, zodat de nodes de simulatietijd gebruiken. Zie [Kaart maken](./mapping.md) en [Navigatie](./navigation.md).
:::

## Maze
```bash
# Laptop
ros2 launch p3dx_gazebo mazeworld.launch.py
```
Bijbehorende kaart voor navigatie: `p3dx_navigation/maps/maze.yaml` (en `maze.pgm`).

## Depot
```bash
# Laptop
ros2 launch p3dx_gazebo depotworld.launch.py
```
Bijbehorende kaart voor navigatie: `p3dx_navigation/maps/depot.yaml` (en `depot.pgm`).

## Warehouse
```bash
# Laptop
ros2 launch p3dx_gazebo warehouseworld.launch.py
```
Bijbehorende kaart voor navigatie: `p3dx_navigation/maps/warehouse.yaml` (en `warehouse.pgm`).

## Argumenten (`mazeworld.launch.py`)

| Argument | Standaard | Beschrijving |
|---|---|---|
| `gui` | `true` | Start de Gazebo-gebruikersinterface |
| `spawn_x`, `spawn_y`, `spawn_z`, `spawn_yaw` | `0.0` | Startpositie van de robot |

Besturen gaat net als bij de echte robot, zie [Teleoperatie](./teleoperation.md).
