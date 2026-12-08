# Installatie development computer

Deze pagina beschrijft de installatie op de development computer (laptop). Voor de Raspberry Pi op de robot, zie [Installatie Raspberry Pi](./raspberry_pi_installation.md).

## Vereisten

* Ubuntu 24.04 (Noble).
* ROS 2 Jazzy (desktop-installatie), volgens de [officiële installatiehandleiding](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).
* `rosdep` en `colcon`:

  ```bash
  # Laptop
  sudo apt install python3-rosdep python3-colcon-common-extensions
  sudo rosdep init   # alleen de eerste keer
  ```

## Repository clonen

:::::{card}

::::{tab-set}

:::{tab-item} Met eigen fork (aanbevolen)

* Maak een account aan bij [GitHub](https://github.com/) en log in.
* Open de [pioneer3dx_ROS2](https://github.com/AvansMechatronica/pioneer3dx_ROS2) repository.
* Maak een fork naar je eigen account door op het **Fork**-icoon te klikken:

![Fork-knop op GitHub](../images/fork.jpg)

* Volg de instructies, maar wijzig de naam van de nieuwe repository niet. Bevestig met **Create Fork**.
* Maak de workspace aan:

```bash
# Laptop
mkdir -p ~/p3dx_ws/src
cd ~/p3dx_ws/src
git clone https://github.com/<jouw_account_naam>/pioneer3dx_ROS2.git
```

*Het gebruik van git (add, commit, push) valt buiten deze documentatie.*

:::

:::{tab-item} Zonder fork

```bash
# Laptop
mkdir -p ~/p3dx_ws/src
cd ~/p3dx_ws/src
git clone https://github.com/AvansMechatronica/pioneer3dx_ROS2.git
```

:::

::::

:::::

:::{note}
Kies de branch van het schooljaar, bijvoorbeeld `git checkout 2027`. De documentatie heeft per branch een eigen versie.
:::

## Workspace bouwen

```bash
# Laptop
cd ~/p3dx_ws/
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Omgeving instellen in `.bashrc`

Voer dit één keer uit, vanuit `~/p3dx_ws`:

```bash
# Laptop
cd ~/p3dx_ws
grep -qxF "source $(pwd)/install/setup.bash" ~/.bashrc || echo "source $(pwd)/install/setup.bash" >> ~/.bashrc
grep -qxF "export ROS_DOMAIN_ID=0" ~/.bashrc || echo "export ROS_DOMAIN_ID=0" >> ~/.bashrc
source ~/.bashrc
```

`ROS_DOMAIN_ID=0` is nodig omdat de firmware van het micro-ROS board domein 0 gebruikt. Op de Pi staat dezelfde waarde.

## Test: simulatie starten

```bash
# Laptop
ros2 launch p3dx_gazebo mazeworld.launch.py
```

Gazebo opent met de P3-DX in een doolhof. Zie [Simulatie](./simulation.md) voor de andere werelden.

## Volgende stappen

* [Installatie Raspberry Pi](./raspberry_pi_installation.md) (als de Pi nog niet klaar is).
* [Echte robot starten](./real_robot_setup.md).
