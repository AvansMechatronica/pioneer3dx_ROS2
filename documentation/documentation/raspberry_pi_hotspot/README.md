# Wifi-hotspot `p3dx1` op de Raspberry Pi + ROS 2 over wifi

Getest op: Raspberry Pi 5, Ubuntu 24.04.5 Server (kernel 6.8.0-raspi), wifi-chip BCM43455 (brcmfmac), ROS 2 Jazzy.

Doel: de Pi (Ubuntu 24.04 Server, ROS 2 Jazzy) in de P3-DX zendt een eigen wifi-netwerk `p3dx1` uit.
De development computer verbindt daarmee en deelt hetzelfde ROS 2-netwerk als de robot.

```
 [Dev-laptop] ~~~ wifi "p3dx1" ~~~ [Raspberry Pi 10.42.0.1] --USB/serieel-- [micro-ROS board]
   10.42.0.x (DHCP)                     |  (optioneel) eth0 -> internet, wordt gedeeld via NAT
```

## 0. Voorbereiding: SSH-toegang vanaf de dev-laptop

Sluit de Pi eerst aan op het thuisnetwerk via **ethernet** (eth0). Voer dit uit op de **laptop**, niet op de Pi (op de Pi zelf wijst de naam `p3dx1` naar 127.0.1.1):

```bash
ssh-keygen -t ed25519                 # alleen als je nog geen sleutel hebt
ssh-copy-id student@<pi-eth0-ip>      # bijv. 192.168.2.43, wachtwoord 1x intypen
```

Optioneel, alleen op een gesloten systeem: sudo zonder wachtwoord (handig voor scripts/automatisering):
```bash
echo 'student ALL=(ALL) NOPASSWD:ALL' | sudo tee /etc/sudoers.d/student
```

## 1. Hotspot installeren (op de Pi)

Doe dit via ethernet of met toetsenbord/scherm, niet via SSH over wifi (wlan0 wordt access point, een bestaande wifi-verbinding valt dan weg).

Download eerst het script {download}`setup_p3dx1_hotspot.sh <./setup_p3dx1_hotspot.sh>` (of gebruik het bestand uit `documentation/documentation/raspberry_pi_hotspot/` in je clone) en kopieer het vanaf de laptop naar de Pi:

```bash
scp setup_p3dx1_hotspot.sh student@<pi-eth0-ip>:~
ssh student@<pi-eth0-ip>
chmod +x setup_p3dx1_hotspot.sh
sudo ./setup_p3dx1_hotspot.sh                    # vraagt om het wifi-wachtwoord
iw dev wlan0 info | grep -E 'type|ssid'          # moet "type AP" en "ssid p3dx1" tonen
sudo reboot                                      # check: hotspot komt vanzelf terug
```

Na verbinden met `p3dx1` is de Pi bereikbaar op `ssh student@10.42.0.1`.

Wat het script doet:
- installeert NetworkManager + dnsmasq-base, iw, rfkill, wireless-regdb en de Pi-wifi-firmware (`linux-firmware-raspi`);
- haalt een rfkill-blokkade weg en laadt de driver `brcmfmac`;
- zet de **snap**-versie van NetworkManager uit als die aanwezig is (zie Problemen oplossen);
- zet de wifi-landcode op NL (persistent via `/etc/modprobe.d`);
- haalt een eventueel bestaand `wifis:`-blok uit netplan weg (backup in `/root/netplan-backup`) en zet cloud-init netwerkbeheer uit, zodat dat niet terugkomt;
- zet andere wifi-verbindingen op niet-automatisch starten en verwijdert oude/dubbele `p3dx1-hotspot`-profielen;
- maakt verbinding `p3dx1-hotspot`: WPA2 (RSN/CCMP), **PMF uit**, 2.4 GHz kanaal 6, power-save uit, `autoconnect` aan;
- `ipv4.method shared`: Pi = `10.42.0.1`, DHCP voor clients in `10.42.0.0/24`, en NAT naar eth0 als daar internet op zit.

Aanpasbaar: `sudo SSID=p3dx1 CHANNEL=11 COUNTRY=NL AP_IP=10.42.0.1/24 ./setup_p3dx1_hotspot.sh`

Handig daarna:
```bash
nmcli con show                         # verbindingen
nmcli dev wifi show-password           # SSID/wachtwoord (+QR-code)
sudo nmcli con modify p3dx1-hotspot wifi-sec.psk 'nieuwWachtwoord' && sudo nmcli con up p3dx1-hotspot
iw dev wlan0 station dump              # verbonden clients
```

Vast IP voor de dev-laptop (optioneel):
```bash
echo "dhcp-host=<MAC-van-laptop>,10.42.0.10" | sudo tee /etc/NetworkManager/dnsmasq-shared.d/p3dx1.conf
sudo nmcli con up p3dx1-hotspot
```

Terug naar normaal: `sudo nmcli con delete p3dx1-hotspot` en eventueel netplan-backup terugzetten uit `/root/netplan-backup`.

## Problemen oplossen

Eerst kijken:
```bash
nmcli dev status; nmcli con show
iw dev wlan0 info                                    # werkend: type AP + ssid p3dx1 + channel 6
sudo journalctl -u NetworkManager -b --no-pager | tail -40
sudo dmesg | grep -iE 'brcm|wlan' | tail -30
```

| Symptoom | Oorzaak | Oplossing |
|---|---|---|
| `wlan0` staat DOWN na installatie Ubuntu | Normaal: niets heeft wlan0 nog geconfigureerd | Gewoon het script draaien |
| Geen `wlan0` / firmware-fouten in dmesg | Firmware ontbreekt of wifi uitgeschakeld | `sudo apt install linux-firmware-raspi`, check `dtoverlay=disable-wifi` in `/boot/firmware/config.txt`, reboot |
| NM zegt "connected", maar hotspot niet zichtbaar; in de log om de ~2,5 s `AP-ENABLED` → `AP-DISABLED`, `Failed to initialize AP interface`, later `ssid-not-found` | **Tweede NetworkManager als snap** (`snap list network-manager`) blijft crashen ("D-Bus service already taken") en pakt bij elke herstart wlan0 af | `sudo snap disable network-manager` (terug: `sudo snap enable network-manager`) en daarna `sudo nmcli con up p3dx1-hotspot` |
| Hotspot start niet met BCM43455 | NM zet standaard WPA-PSK-SHA256/PMF aan, dat de Pi-chip in AP-modus slecht ondersteunt | `sudo nmcli con modify p3dx1-hotspot wifi-sec.pmf disable` |
| Twee profielen `p3dx1-hotspot` | Script/commando twee keer uitgevoerd | `nmcli con show`, de inactieve verwijderen met `sudo nmcli con delete <UUID>` |
| `brcmf_fw_crashed: Firmware has halted` in dmesg | Vaak power save of te zwakke voeding | Power save uit (zit in profiel); gebruik een 5V/5A-voeding (melding "power supply is not capable of supplying 5A") |
| Laptop heeft geen internet meer | Laptop routeert alles via de Pi; Pi heeft geen internet op eth0 | Ethernet-kabel in de Pi, of op de laptop de default route via een ander netwerk |
| Meldingen `vndr ie set error : -52` | Onschuldig | Negeren |

## 2. ROS 2 over de hotspot

Zet op **beide** machines in `~/.bashrc` (na `source /opt/ros/jazzy/setup.bash`):

```bash
export ROS_DOMAIN_ID=0                          # firmware micro-ROS board gebruikt domein 0
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET     # niet LOCALHOST, anders zie je elkaar niet
# export RMW_IMPLEMENTATION=rmw_fastrtps_cpp     # Jazzy-default; moet op beide gelijk zijn
```

Test:
```bash
# Pi:      ros2 run demo_nodes_cpp talker
# Laptop:  ros2 run demo_nodes_cpp listener
ros2 multicast receive     # laptop  } controleert of multicast over de
ros2 multicast send        # Pi      } hotspot werkt (DDS-discovery gebruikt multicast)
```

Aandachtspunten:
- **Firewall laptop**: bij `ufw` het hotspot-subnet toestaan: `sudo ufw allow from 10.42.0.0/24`.
- **Laptop met twee netwerken** (wifi `p3dx1` + ethernet/andere wifi): werkt, DDS praat over alle interfaces. Lukt discovery niet, beperk DDS dan tot de wifi-interface (Fast DDS XML-profiel of `CYCLONEDDS_URI` met `<NetworkInterface name="wlp..."/>`).
- **Grote berichten over wifi** (camera, pointcloud, `/map`): gebruik `BEST_EFFORT` QoS of compressed image transport. Discovery-problemen of veel netwerkverkeer: overweeg `rmw_zenoh_cpp` (zit in Jazzy, `ros2 run rmw_zenoh_cpp rmw_zenohd` op de Pi), dan wel op beide machines.
- **Tijd**: de Pi heeft geen RTC en zonder internet loopt de klok verkeerd, wat TF/`message_filters` breekt. Installeer `chrony` op beide; laat de laptop naar de Pi syncen (`server 10.42.0.1 iburst` op de laptop, `allow 10.42.0.0/24` + `local stratum 10` op de Pi), of andersom.

## 3. micro-ROS agent

De agent draait op de Pi en koppelt het micro-ROS board aan het DDS-netwerk. Alles wat het board publiceert is daarna ook op de laptop zichtbaar, zolang `ROS_DOMAIN_ID` gelijk is (start de agent in een shell waar die variabelen gezet zijn).

Normaal start `robot.launch.py` de agent, zie [Echte robot starten](../real_robot_setup.md). Alleen de agent, om te testen:

```bash
ros2 launch p3dx_bringup usb.launch.py
# of direct:
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0 -b 115200
```

Tip: start `robot.launch.py` met een systemd-service, zodat de robot na het aanzetten zonder SSH klaarstaat.
