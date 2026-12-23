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

De launch start [joy_linux](https://index.ros.org/p/joy_linux/) (leest de gamepad) en [teleop_twist_joy](https://index.ros.org/p/teleop_twist_joy/), die de stickstanden omzet naar `geometry_msgs/msg/Twist` op `/cmd_vel`. Daar luistert de ESP32 (`p3dx_controller`) naar.

Er zijn twee gamepads ingesteld, te kiezen met `connection:=`:

| `connection:=` | Gamepad | Device | Configuratie |
|---|---|---|---|
| `usb` (standaard) | Esperanza USB-gamepad, **ANALOG**-led aan | `/dev/input/by-id/usb-0810_USB_Gamepad-joystick` | `joy_usb_*.yaml` |
| `bluetooth` | PS4-controller (DualShock 4) | automatisch gezocht op de naam "Wireless Controller" | `joy_bluetooth_*.yaml` |

```bash
# Laptop, Esperanza via USB
ros2 launch p3dx_bringup joy_teleop.launch.py

# Laptop, PS4-controller via Bluetooth
ros2 launch p3dx_bringup joy_teleop.launch.py connection:=bluetooth
```

Een ander device kies je met `dev:=`, bijvoorbeeld `dev:=/dev/input/js1`. Welk device gekozen is, staat in de log op de regel `Joystick: ...`.

Samen met de rest van de laptoptools:

```bash
# Laptop
ros2 launch p3dx_bringup laptop.launch.py joy:=true
ros2 launch p3dx_bringup laptop.launch.py joy:=true joy_connection:=bluetooth
```

Bediening (standaard, `joy_<connection>_right_handed.yaml`):
- **R1** (rechter bovenste knop) ingedrukt houden: besturing aan. Zonder R1 rijdt de robot niet.
- **Linker joystick omhoog/omlaag**: vooruit/achteruit rijden (max. 1,0 m/s).
- **Linker joystick links/rechts**: draaien (max. 1,0 rad/s).

Linkshandig (`left_handed:=true`, `joy_<connection>_left_handed.yaml`):

```bash
# Laptop
ros2 launch p3dx_bringup joy_teleop.launch.py left_handed:=true
```

- **L1** (linker bovenste knop) ingedrukt houden: besturing aan.
- **Rechter joystick omhoog/omlaag**: vooruit/achteruit rijden (max. 0,5 m/s).
- **Rechter joystick links/rechts**: draaien (max. 0,5 rad/s).

**Langzamer rijden**: met `speed_scale:=` (0.0 t/m 1.0, standaard 1.0) verlaag je de maximale snelheid van rijden en draaien:

```bash
# Laptop, 30% van de maximale snelheid
ros2 launch p3dx_bringup joy_teleop.launch.py speed_scale:=0.3
```

De schaal wordt vermenigvuldigd met `scale_linear` en `scale_angular` uit het gekozen yaml-bestand. Met `speed_scale:=0.5` rijd je rechtshandig dus max. 0,5 m/s en linkshandig max. 0,25 m/s. De waarde ligt vast bij het starten: voor een andere snelheid start je de launch opnieuw. Bij een waarde buiten 0.0 t/m 1.0 stopt de launch met een foutmelding.

Veiligheid: laat je R1/L1 los, dan stuurt teleop één keer snelheid 0. Ontvangt de ESP32 500 ms geen `cmd_vel`, dan zet hij de motoren zelf uit. Zorg dat er maar één teleop draait: twee `teleop_twist_joy_node`'s sturen tegelijk op `/cmd_vel` (controleer met `ros2 topic info /cmd_vel -v`).

**PS4-controller koppelen** (eenmalig):
1. Houd **Share + PS** ingedrukt tot de lichtbalk snel wit knippert.
2. Koppel met `bluetoothctl`:
   ```bash
   bluetoothctl
   scan on                     # wacht op "Wireless Controller", noteer het MAC-adres
   pair XX:XX:XX:XX:XX:XX
   trust XX:XX:XX:XX:XX:XX
   connect XX:XX:XX:XX:XX:XX
   ```
3. Daarna verbindt hij opnieuw met alleen de **PS**-knop. Met `ls /dev/input/js*` zie je de extra joystick.

**Knoppen en assen controleren**: start de launch en kijk met `ros2 topic echo /joy` welke index in `axes`/`buttons` verandert. Pas zo nodig de nummers in de yaml-bestanden in `p3dx_bringup/config/` aan.

:::

::::

:::::
