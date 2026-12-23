# Bestanden kopiëren met SFTP

Deze pagina beschrijft hoe je bestanden kopieert tussen de laptop en de Raspberry Pi, bijvoorbeeld een kaart, een rosbag of een configuratiebestand. Alle commando's draaien op de laptop.

Gebruik hiervoor **SFTP**: FTP via de bestaande SSH-verbinding. Op de Pi hoef je geen aparte FTP-server te installeren, en wachtwoorden en bestanden gaan versleuteld over het netwerk. Kun je inloggen met `ssh student@10.42.0.1`, dan werkt SFTP normaal gesproken ook.

## Verbindingsgegevens

| Instelling | Waarde |
|---|---|
| Protocol | SFTP |
| Host | `10.42.0.1` via de hotspot `p3dx1`, of het IP-adres van `eth0` via ethernet |
| Poort | `22` |
| Gebruiker | `student` |
| Wachtwoord | het wachtwoord van `student` op de Pi, of je SSH-sleutel |

Zie [Raspberry Pi hotspot](./raspberry_pi_hotspot/README.md) voor de hotspot en het instellen van SSH.

## Met FileZilla

FileZilla is een grafisch programma voor Linux, Windows en macOS. Installeren op Ubuntu:

```bash
# Laptop
sudo apt install filezilla
```

1. Open **Bestand > Sitebeheer** en maak een nieuwe site.
2. Kies als protocol **SFTP - SSH File Transfer Protocol** en vul de gegevens uit de tabel in.
3. Klik op **Verbinden** en accepteer de eerste keer de sleutel van de Pi.
4. Links staan de bestanden van de laptop, rechts die van de Pi. Sleep een bestand of map naar de andere kant om het te kopiëren.

## Met de bestandsbeheerder van Ubuntu

Open **Bestanden**, ga naar **Andere locaties** (of **Netwerk**) en vul als serveradres in:

```text
sftp://student@10.42.0.1/home/student
```

De map van de Pi gedraagt zich daarna als een gewone map.

## Met de opdrachtregel

```bash
# Laptop
sftp student@10.42.0.1
```

Je krijgt een `sftp>`-prompt met deze commando's:

| Commando | Functie |
|---|---|
| `ls`, `cd <map>`, `pwd` | Bladeren op de Pi |
| `lls`, `lcd <map>`, `lpwd` | Bladeren op de laptop |
| `put <bestand>` | Van de laptop naar de Pi |
| `get <bestand>` | Van de Pi naar de laptop |
| `put -r <map>`, `get -r <map>` | Een hele map kopiëren |
| `exit` | Afsluiten |

Voor één bestand of map is `scp` sneller:

```bash
# Laptop
scp mijn_bestand.yaml student@10.42.0.1:~/          # laptop -> Pi
scp student@10.42.0.1:~/mijn_bestand.yaml .         # Pi -> laptop
scp -r student@10.42.0.1:~/mijn_map .               # hele map, Pi -> laptop
```

## Aandachtspunten

* `student` mag alleen schrijven in de eigen home-map. Kopieer systeembestanden (bijvoorbeeld voor `/etc`) eerst naar `~` en verplaats ze daarna op de Pi met `sudo mv`.
* Een bestaand bestand met dezelfde naam wordt door `put`, `get` en `scp` zonder waarschuwing overschreven.
* Gebruik voor de broncode in `~/p3dx_ws/src` liever `git`, zodat de versies op de Pi en de laptop gelijk blijven.
* Kopieer grote bestanden, zoals rosbags, bij voorkeur via ethernet of als de robot niet rijdt. Ze belasten de wifi-hotspot.
* `Connection refused` of een time-out: controleer met `ping 10.42.0.1` of je met de Pi verbonden bent en of `ssh` werkt.
