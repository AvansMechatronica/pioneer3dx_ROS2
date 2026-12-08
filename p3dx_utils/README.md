# p3dx_utils

Hulpprogramma's voor de Pioneer P3-DX.

## Status monitor

Grafische status monitor (PyQt5) voor de robot. Draait op de development computer (laptop).

### Topics

| Topic | Type | Richting |
|---|---|---|
| `/p3dx/status` | `p3dx_interfaces/Status` | abonneert (BEST_EFFORT) |
| `/p3dx/reset` | `std_msgs/Bool` | publiceert (knop **Reset Robot**) |

### Weergave

* **System Status**: `motor_enable` en `error`.
* **Power**: accuspanning in volt (groen > 13 V, geel > 11,5 V, anders rood).
* **Bumpers**: voor- en achterbumper.
* **WiFi**: `wifi_rssi`, een overblijfsel van de wifi-variant van micro-ROS en niet meer in gebruik.
* **Log** met een knop **Clear Log**.

### Starten

```bash
ros2 launch p3dx_bringup laptop.launch.py   # status monitor + RViz
# of alleen de status monitor:
ros2 run p3dx_utils p3dx_status_monitor
```

### Vereisten

```bash
sudo apt install python3-pyqt5
```

### Problemen

* **GUI start niet**: controleer PyQt5 met `python3 -c "import PyQt5; print('OK')"` en of de workspace gesourced is.
* **Geen gegevens**: controleer of de robot draait en of `/p3dx/status` binnenkomt: `ros2 topic echo /p3dx/status --once`. Controleer ook `ROS_DOMAIN_ID` (moet `0` zijn).
