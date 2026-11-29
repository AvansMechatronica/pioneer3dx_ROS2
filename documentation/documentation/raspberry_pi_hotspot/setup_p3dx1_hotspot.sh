#!/usr/bin/env bash
# Zet een persistente WiFi-hotspot "p3dx1" op een Raspberry Pi met Ubuntu 24.04 Server.
# Gebruik:  sudo ./setup_p3dx1_hotspot.sh            (vraagt om het wachtwoord)
#           sudo HOTSPOT_PSK='geheim123' ./setup_p3dx1_hotspot.sh
# Optioneel: SSID, WIFI_IF, COUNTRY, CHANNEL, AP_IP als omgevingsvariabelen.
#
# LET OP: voer dit uit via ethernet of toetsenbord/scherm, NIET via SSH over wifi:
# wlan0 wordt omgezet naar access point en een bestaande wifi-verbinding valt weg.
set -euo pipefail

SSID="${SSID:-p3dx1}"
WIFI_IF="${WIFI_IF:-wlan0}"
COUNTRY="${COUNTRY:-NL}"
CHANNEL="${CHANNEL:-6}"          # 2.4 GHz kanaal 1, 6 of 11
AP_IP="${AP_IP:-10.42.0.1/24}"   # IP van de Pi op het hotspot-netwerk
CON_NAME="${SSID}-hotspot"

[[ $EUID -eq 0 ]] || { echo "Start met sudo."; exit 1; }

if [[ -z "${HOTSPOT_PSK:-}" ]]; then
  read -rsp "WiFi-wachtwoord voor ${SSID} (min. 8 tekens): " HOTSPOT_PSK; echo
fi
(( ${#HOTSPOT_PSK} >= 8 && ${#HOTSPOT_PSK} <= 63 )) || { echo "Wachtwoord moet 8-63 tekens zijn."; exit 1; }

echo "==> Pakketten installeren (NetworkManager, dnsmasq-base, iw)"
apt-get update -qq
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq network-manager dnsmasq-base iw rfkill wireless-regdb
# Pi-firmware voor de Broadcom/Cypress wifi-chip (Pi 4/5), als die nog ontbreekt
DEBIAN_FRONTEND=noninteractive apt-get install -y -qq linux-firmware-raspi || true

echo "==> Wifi-chip activeren"
rfkill unblock wifi || true
modprobe brcmfmac 2>/dev/null || true
if grep -qsE '^\s*dtoverlay=disable-wifi' /boot/firmware/config.txt; then
  echo "    LET OP: 'dtoverlay=disable-wifi' staat in /boot/firmware/config.txt. Verwijder die regel en reboot."
  exit 1
fi
for i in $(seq 1 10); do ip link show "${WIFI_IF}" >/dev/null 2>&1 && break; sleep 1; done
if ! ip link show "${WIFI_IF}" >/dev/null 2>&1; then
  echo "    Interface ${WIFI_IF} niet gevonden. Beschikbaar:"; ip -br link
  echo "    Controleer: dmesg | grep -i brcm   (firmware-fouten?) en reboot na de installatie hierboven."
  exit 1
fi

echo "==> Wifi-landcode ${COUNTRY} vastleggen"
echo "options cfg80211 ieee80211_regdom=${COUNTRY}" > /etc/modprobe.d/cfg80211-regdom.conf
iw reg set "${COUNTRY}" || true

echo "==> Controleren of netplan/systemd-networkd ${WIFI_IF} niet al beheert"
if grep -Rqs "wifis:" /etc/netplan/ 2>/dev/null; then
  echo "    Gevonden: een 'wifis:'-blok in /etc/netplan/ (bijv. door Raspberry Pi Imager/cloud-init)."
  echo "    Dat blok conflicteert met de hotspot. Backup in /root/netplan-backup en blok verwijderen..."
  mkdir -p /root/netplan-backup && cp -a /etc/netplan/*.yaml /root/netplan-backup/
  for f in /etc/netplan/*.yaml; do
    python3 - "$f" <<'PY'
import sys, yaml
p = sys.argv[1]
d = yaml.safe_load(open(p)) or {}
n = d.get("network", {})
if "wifis" in n:
    n.pop("wifis")
    yaml.safe_dump(d, open(p, "w"), default_flow_style=False)
    print("    wifis verwijderd uit", p)
PY
  done
  # voorkom dat cloud-init de netplan-config terugzet
  mkdir -p /etc/cloud/cloud.cfg.d
  echo "network: {config: disabled}" > /etc/cloud/cloud.cfg.d/99-disable-network-config.cfg
fi

# Een tweede NetworkManager als snap vecht met de systeemversie om wlan0 (AP valt steeds weg)
if command -v snap >/dev/null && snap list network-manager >/dev/null 2>&1; then
  echo "==> Snap 'network-manager' gevonden: uitschakelen (terug te draaien met: snap enable network-manager)"
  snap disable network-manager || true
fi
systemctl enable --now NetworkManager
netplan apply || true
nmcli dev set "${WIFI_IF}" managed yes || true
sleep 2

echo "==> Andere wifi-verbindingen niet meer automatisch laten starten"
nmcli -t -f NAME,TYPE con show | awk -F: '$2=="802-11-wireless"{print $1}' | while read -r c; do
  [[ "$c" == "${CON_NAME}" ]] && continue
  echo "    autoconnect uit: $c"; nmcli con modify "$c" connection.autoconnect no || true
done

echo "==> Hotspot-verbinding ${CON_NAME} aanmaken"
while nmcli con delete "${CON_NAME}" >/dev/null 2>&1; do :; done  # ook dubbele
nmcli con add type wifi ifname "${WIFI_IF}" con-name "${CON_NAME}" ssid "${SSID}" \
  autoconnect yes connection.autoconnect-priority 100 \
  802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel "${CHANNEL}" \
  802-11-wireless.powersave 2 \
  wifi-sec.key-mgmt wpa-psk wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
  wifi-sec.pmf disable wifi-sec.psk "${HOTSPOT_PSK}" \
  ipv4.method shared ipv4.addresses "${AP_IP}" \
  ipv6.method disabled

nmcli con up "${CON_NAME}"

echo
echo "==> Klaar. Status:"
nmcli -f GENERAL.STATE,IP4.ADDRESS dev show "${WIFI_IF}"
echo
echo "SSID: ${SSID}   Pi-adres: ${AP_IP%/*}   Clients krijgen via DHCP een adres in ${AP_IP%.*}.x"
echo "Heeft de Pi internet via eth0, dan deelt NetworkManager dat automatisch (NAT) met de clients."
