# Raspberry Pi-image en robotnaam

Voor de Raspberry Pi op de robot is een kant-en-klare image beschikbaar. Deze pagina beschrijft hoe je de image op een SD-kaart schrijft en hoe je daarna de robot een eigen naam geeft: `p3dx<n>`, waarbij `<n>` het nummer van de robot is. Ook lees je hoe je de Pi tijdelijk met een bestaand wifi-netwerk verbindt. Met de image hoef je de stappen uit [Installatie Raspberry Pi](./raspberry_pi_installation.md) niet zelf uit te voeren.

Na het schrijven van de image heeft elke robot dezelfde instellingen:

| Instelling | Waarde in de image | Na het wijzigen (robot 2) |
|---|---|---|
| Hostnaam | `p3dx1` | `p3dx2` |
| Naam van het wifi-accesspoint (SSID) | `p3dx1` | `p3dx2` |
| Wachtwoord van het accesspoint | `Geheim12!` | `Geheim12!` |
| Gebruikersnaam | `student` | `student` |
| Wachtwoord van `student` | `Geheim!` | `Geheim!` |
| IP-adres van de Pi op het accesspoint | `10.42.0.1` | `10.42.0.1` |

## 1. Image downloaden

Download de image van de [SharePoint-omgeving van Avans](https://avans.sharepoint.com/sites/AEI-ROS-Robot-Operating-System0841/Shared%20Documents/Forms/AllItems.aspx?id=%2Fsites%2FAEI%2DROS%2DRobot%2DOperating%2DSystem0841%2FShared%20Documents%2FPublic%20files%2FROS2%2FPioneer%2D3DX&p=true&ga=1&share=cgonFcbunbHlTqJjZN0s8Z6mEgUDWGPtfYzVrNNY2GIdLjRubQ&lpmkr=c47UWAR0tcg). Hiervoor heb je een Avans-account nodig.

## 2. Image op de SD-kaart schrijven

Je hebt een SD-kaart nodig die minstens zo groot is als de uitgepakte image, en een computer met een kaartlezer.

:::{warning}
Alle gegevens op de SD-kaart worden gewist. Controleer goed of je de juiste schijf kiest.
:::

1. Installeer [Raspberry Pi Imager](https://www.raspberrypi.com/software/) en start het programma. De namen hieronder horen bij versie 2; in een andere versie of taal kunnen ze afwijken.
2. **Device**: kies **Raspberry Pi 5** en klik op **Next**.
3. **OS**: kies onderaan de lijst **Use custom** en selecteer de gedownloade image. Imager leest onder andere `.img`, `.zip`, `.gz` en `.xz`, dus een ingepakte image in zo'n formaat hoef je niet eerst uit te pakken. Klik op **Next**.
4. **Storage**: kies de SD-kaart. Laat **Exclude system drives** aangevinkt. Klik op **Next**.
5. **Customisation**: deze stap verschijnt meestal niet bij een eigen image. Verschijnt hij wel, kies dan **Skip customisation**. De naam wijzig je in stap 3 van deze pagina.
6. **Writing**: controleer de samenvatting, klik op **Write** en bevestig met **I understand, erase and write**.
7. Wacht tot het schrijven en de controle klaar zijn en klik op **Finish**. Werp de kaart veilig uit als Imager dat niet zelf heeft gedaan.

Meer uitleg staat in de [documentatie van Raspberry Pi Imager](https://www.raspberrypi.com/documentation/computers/imager.html).

## 3. Hostnaam en accesspoint wijzigen

:::{note}
Zet robots met een nieuwe SD-kaart één voor één aan. Tot je de naam wijzigt, zenden ze allemaal het netwerk `p3dx1` uit en weet je niet met welke robot je verbonden bent.
:::

Steek de SD-kaart in de Pi en zet de robot aan. Download op de laptop de scripts {download}`set_robot_name.sh <./raspberry_pi_image/set_robot_name.sh>` en {download}`wifi_mode.sh <./raspberry_pi_image/wifi_mode.sh>`. Ze staan ook in de repository, in `documentation/documentation/raspberry_pi_image/`.

Verbind de laptop met het wifi-netwerk `p3dx1`, kopieer de scripts naar de Pi en log in. De wachtwoorden staan in de tabel bovenaan deze pagina.

```bash
# Laptop, in de map met de scripts
scp set_robot_name.sh wifi_mode.sh student@10.42.0.1:~
ssh student@10.42.0.1
```

Start het script met het nummer van jouw robot, bijvoorbeeld `2` voor `p3dx2`:

```bash
# Raspberry Pi
chmod +x set_robot_name.sh wifi_mode.sh
sudo ./set_robot_name.sh 2
```

Het script wijzigt de hostnaam en de naam van het accesspoint en vraagt daarna of de Pi mag herstarten.

### Na de herstart

Het accesspoint krijgt pas bij de herstart de nieuwe naam. Je verbinding valt dan weg. Verbind de laptop daarna met het netwerk `p3dx2`; het wifi-wachtwoord is niet veranderd. Het adres van de Pi blijft `10.42.0.1`:

```bash
# Laptop
ssh student@10.42.0.1 hostname       # p3dx2
```

Waar in de rest van deze documentatie `p3dx1` staat, lees je voortaan de naam van jouw robot.

:::{warning}
Alle robots gebruiken `ROS_DOMAIN_ID=0` en dezelfde topicnamen; een andere hostnaam verandert dat niet. Sluit daarom geen twee ingeschakelde robots op hetzelfde ethernet-netwerk aan: een `/cmd_vel` van de ene laptop kan dan beide robots laten rijden.
:::

### Handmatig, zonder script

Vul bij `NIEUW` de naam van jouw robot in en voer de commando's in dezelfde terminal uit:

```bash
# Raspberry Pi
OUD=$(hostname)       # p3dx1 bij een nieuwe image
NIEUW=p3dx2           # <- pas het nummer aan

# Voorkom dat cloud-init bij het opstarten de oude naam terugzet
sudo touch /etc/cloud/cloud-init.disabled

# Hostnaam
sudo hostnamectl set-hostname "$NIEUW"
sudo sed -i "s/\b$OUD\b/$NIEUW/g" /etc/hosts
grep -qw "$NIEUW" /etc/hosts || echo "127.0.1.1 $NIEUW" | sudo tee -a /etc/hosts

# Accesspoint: naam van het netwerk (SSID) en van het verbindingsprofiel
sudo nmcli con modify "$OUD-hotspot" connection.id "$NIEUW-hotspot" 802-11-wireless.ssid "$NIEUW"
```

De melding `sudo: unable to resolve host` kan tussendoor verschijnen en is onschuldig. Controleer het resultaat voordat je herstart:

```bash
# Raspberry Pi
hostnamectl --static                                                  # p3dx2
grep 127.0.1.1 /etc/hosts                                             # 127.0.1.1 p3dx2
nmcli -f connection.id,802-11-wireless.ssid con show "$NIEUW-hotspot"  # p3dx2-hotspot en p3dx2
```

Klopt alles, herstart dan de Pi:

```bash
# Raspberry Pi
sudo reboot
```

## 4. Wisselen tussen accesspoint en bestaand wifi-netwerk

Met `wifi_mode.sh` verbind je de Pi met een bestaand wifi-netwerk, bijvoorbeeld om via internet updates te installeren. De Pi kan niet tegelijk accesspoint zijn en met een wifi-netwerk verbonden zijn.

```bash
# Raspberry Pi
sudo ./wifi_mode.sh wifi "MijnNetwerk"     # verbinden; vraagt om het wifi-wachtwoord
sudo ./wifi_mode.sh ap                     # terug naar het accesspoint
sudo ./wifi_mode.sh status                 # huidige modus, IP-adres en laatste wissel
```

* **Je SSH-verbinding via wifi valt weg bij elke wissel.** De wissel loopt op de Pi gewoon door.
* **Naar een wifi-netwerk**: verbind de laptop met hetzelfde netwerk en log in met `ssh student@<ip-adres>`. Het nieuwe IP-adres van de Pi vind je in de router, bij de hostnaam van de robot.
* **Verbinden mislukt**: na ongeveer 2 minuten start de Pi het accesspoint weer. Log daar in en bekijk de oorzaak met `sudo ./wifi_mode.sh status`.
* **Na een herstart** start de Pi altijd met het accesspoint. Kun je de Pi niet meer vinden, zet hem dan uit en weer aan.
* **Niet ondersteund**: netwerken waarop je met een gebruikersnaam inlogt, zoals eduroam, en verborgen netwerken.

:::{warning}
Verbind nooit twee ingeschakelde robots met hetzelfde wifi-netwerk. Ze gebruiken dezelfde `ROS_DOMAIN_ID` en topicnamen, dus een `/cmd_vel` kan dan beide robots laten rijden.
:::

## Problemen oplossen

| Symptoom | Oplossing |
|---|---|
| `nmcli` meldt `unknown connection` | Het profiel heeft een andere naam. Zoek die op met `nmcli con show` en gebruik die naam in plaats van `"$OUD-hotspot"`. |
| Na de herstart is geen accesspoint zichtbaar | Sluit de Pi aan via ethernet, of met toetsenbord en scherm. Controleer `snap list network-manager`; staat die erin, voer dan `sudo snap disable network-manager` uit en herstart. Zie ook [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md). |
| Een script meldt `geen accesspoint gevonden` | Maak het accesspoint aan met `setup_p3dx1_hotspot.sh`, zie [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md). |
| De laptop ziet nog `p3dx1` | Zet wifi op de laptop uit en aan. Blijft het netwerk zichtbaar, dan staat er mogelijk nog een andere robot met die naam aan. |
| `ssh` meldt `REMOTE HOST IDENTIFICATION HAS CHANGED` | Elke robot heeft op zijn eigen accesspoint het adres `10.42.0.1`. Weet je zeker dat je met de juiste robot verbonden bent, voer dan op de laptop `ssh-keygen -R 10.42.0.1` uit en log opnieuw in. |
