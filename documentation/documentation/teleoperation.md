# Teleoperatie

Zowel in simulatie als op de echte robot kun je de robot handmatig besturen, met een toetsenbord of een joystick. De commando's draaien op de laptop. De P3-DX is een differential-drive robot: hij kan vooruit, achteruit en draaien, maar niet zijwaarts schuiven.

:::::{card}

::::{tab-set}

:::{tab-item} Toetsenbord

Start [teleop_twist_keyboard](https://index.ros.org/r/teleop_twist_keyboard/):

```bash
# Laptop
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Toetsen (het terminalvenster moet actief zijn):
- **i**: vooruit rijden.
- **,**: achteruit rijden.
- **j**: linksom draaien (tegen de klok in).
- **l**: rechtsom draaien (met de klok mee).
- **u / o / m / .**: rijden en draaien tegelijk (bocht).
- **k**: stoppen.
- **q / z**: alle snelheden hoger / lager.
:::

:::{tab-item} Joystick

Getest met een Logitech F710 gamepad. Zet de schakelaar aan de bovenkant op **X** (XInput); de **MODE**-led moet uit zijn.

```bash
# Laptop
ros2 launch p3dx_bringup joy_teleop.launch.py
```

of samen met de rest van de laptoptools:

```bash
# Laptop
ros2 launch p3dx_bringup laptop.launch.py joy:=true
```

Bediening (standaard, `joy_right_handed.yaml`):
- **RB** (rechter bovenste knop) ingedrukt houden: besturing aan. Zonder RB rijdt de robot niet.
- **Linker joystick omhoog/omlaag**: vooruit/achteruit rijden (max. 1,0 m/s).
- **Linker joystick links/rechts**: draaien (max. 1,0 rad/s).

Linkshandig (`left_handed:=true`, `joy_left_handed.yaml`):

```bash
# Laptop
ros2 launch p3dx_bringup joy_teleop.launch.py left_handed:=true
```

- **LB** (linker bovenste knop) ingedrukt houden: besturing aan.
- **Rechter joystick omhoog/omlaag**: vooruit/achteruit rijden (max. 0,5 m/s).
- **Rechter joystick links/rechts**: draaien (max. 0,5 rad/s).

:::

::::

:::::
