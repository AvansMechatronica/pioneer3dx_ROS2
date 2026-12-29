#!/usr/bin/env bash
# Geeft de robot een nieuwe naam: hostnaam en wifi-accesspoint (SSID) worden allebei p3dx<n>.
# Gebruik (op de Pi):  sudo ./set_robot_name.sh 2          -> p3dx2
#                      sudo ./set_robot_name.sh 2 --reboot  -> zonder vragen, herstart meteen
#
# Het accesspoint krijgt de nieuwe naam pas na een herstart, dus een SSH-verbinding
# via het accesspoint blijft tijdens het script gewoon werken.
set -euo pipefail

stop() { echo "FOUT: $*" >&2; exit 1; }
gebruik() { echo "Gebruik: sudo $0 <robotnummer> [--reboot]   (bijv. 'sudo $0 2' voor p3dx2)"; }

NUMMER="${1:-}"; NUMMER="${NUMMER#p3dx}"
[[ "$NUMMER" =~ ^[1-9][0-9]{0,2}$ ]] || { gebruik; exit 1; }
[[ -z "${2:-}" || "${2:-}" == "--reboot" ]] || { gebruik; exit 1; }
[[ $EUID -eq 0 ]] || stop "start met sudo."

NIEUW="p3dx${NUMMER}"
OUD="$(hostnamectl --static)"

# Zoek het accesspointprofiel. Dit gebeurt vóór de eerste wijziging, zodat er niets half verandert.
AP=""; AANTAL=0
while IFS=: read -r uuid type; do
  [[ "$type" == "802-11-wireless" ]] || continue
  [[ "$(nmcli -g 802-11-wireless.mode con show "$uuid")" == "ap" ]] || continue
  AANTAL=$((AANTAL + 1)); AP="$uuid"
done < <(nmcli -t -f UUID,TYPE con show)
(( AANTAL > 0 )) || stop "geen accesspoint gevonden. Maak het eerst aan met setup_p3dx1_hotspot.sh."
(( AANTAL == 1 )) || stop "er zijn $AANTAL accesspointprofielen. Verwijder de overbodige met 'nmcli con show' en 'sudo nmcli con delete <UUID>'."

echo "Hostnaam:    ${OUD} -> ${NIEUW}"
echo "Accesspoint: $(nmcli -e no -g 802-11-wireless.ssid con show "$AP") -> ${NIEUW}"

# cloud-init zou bij het opstarten de oude naam kunnen terugzetten
if [[ -d /etc/cloud ]]; then touch /etc/cloud/cloud-init.disabled; fi

# /etc/hosts: de regel 127.0.1.1 hoort bij de eigen hostnaam
if grep -qE '^127\.0\.1\.1[[:space:]]' /etc/hosts; then
  sed -i -E "s/^127\.0\.1\.1[[:space:]].*/127.0.1.1 ${NIEUW}/" /etc/hosts
else
  echo "127.0.1.1 ${NIEUW}" >> /etc/hosts
fi
hostnamectl set-hostname "$NIEUW"
nmcli con modify "$AP" connection.id "${NIEUW}-hotspot" 802-11-wireless.ssid "$NIEUW"

echo
echo "Klaar. Na een herstart zendt de Pi het netwerk '${NIEUW}' uit, met hetzelfde wachtwoord."
echo "Verbind de laptop dan met '${NIEUW}' en log in met: ssh ${SUDO_USER:-student}@10.42.0.1"

if [[ "${2:-}" != "--reboot" ]]; then
  read -rp "Nu herstarten? [j/N] " antwoord || antwoord=""
  [[ "$antwoord" =~ ^[jJyY]$ ]] || { echo "Herstart later zelf met: sudo reboot"; exit 0; }
fi
echo "De Pi herstart nu."
systemctl reboot
