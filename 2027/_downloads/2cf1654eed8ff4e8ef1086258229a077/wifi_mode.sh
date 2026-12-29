#!/usr/bin/env bash
# Wisselt de wifi van de Pi tussen een bestaand wifi-netwerk en het eigen accesspoint.
# Gebruik (op de Pi):
#   sudo ./wifi_mode.sh wifi "<netwerknaam>"   verbinden met een bestaand wifi-netwerk
#   sudo ./wifi_mode.sh ap                     terug naar het accesspoint
#   sudo ./wifi_mode.sh status                 huidige modus, IP-adres en laatste wissel
#
# De Pi heeft één wifi-chip: accesspoint en wifi-netwerk kunnen niet tegelijk. Bij het wisselen
# valt een SSH-verbinding via wifi weg; de wissel zelf loopt op de achtergrond door.
# Lukt verbinden niet, dan komt het accesspoint vanzelf terug. Ook na een herstart start
# de Pi altijd met het accesspoint.
set -euo pipefail

WIFI_IF="${WIFI_IF:-wlan0}"
LOG=/var/log/p3dx_wifi_mode.log
UNIT=p3dx-wifi-mode
SELF="$(readlink -f "$0")"

stop() { echo "FOUT: $*" >&2; exit 1; }
gebruik() { sed -n '3,6p' "$SELF" | sed 's/^# \{0,1\}//'; }
veld() { nmcli -e no -g "$2" con show "$1"; }   # veld <uuid> <eigenschap>
log() { echo "$(date '+%F %T')  $*" >> "$LOG"; }

# UUID's van wifi-profielen: zoek_profielen ap | zoek_profielen infrastructure [ssid]
zoek_profielen() {
  local uuid type modus
  while IFS=: read -r uuid type; do
    [[ "$type" == "802-11-wireless" ]] || continue
    modus="$(veld "$uuid" 802-11-wireless.mode)"
    [[ "${modus:-infrastructure}" == "$1" ]] || continue
    [[ $# -lt 2 || "$(veld "$uuid" 802-11-wireless.ssid)" == "$2" ]] || continue
    echo "$uuid"
  done < <(nmcli -t -f UUID,TYPE con show)
}

ap_profiel() {
  local -a ap
  mapfile -t ap < <(zoek_profielen ap)
  (( ${#ap[@]} > 0 )) || stop "geen accesspoint gevonden. Maak het eerst aan met setup_p3dx1_hotspot.sh."
  (( ${#ap[@]} == 1 )) || stop "er zijn ${#ap[@]} accesspointprofielen. Verwijder de overbodige met 'nmcli con show' en 'sudo nmcli con delete <UUID>'."
  echo "${ap[0]}"
}

actief_uuid() { nmcli -g GENERAL.CON-UUID dev show "$WIFI_IF" 2>/dev/null || true; }
ip_adres() { nmcli -g IP4.ADDRESS dev show "$WIFI_IF" 2>/dev/null | head -n1 | cut -d/ -f1; }

start_wissel() {   # op de achtergrond, zodat het wegvallen van SSH de wissel niet afbreekt
  systemctl is-active --quiet "$UNIT" && stop "er loopt al een wissel. Wacht een minuut en probeer het opnieuw."
  systemd-run --quiet --collect --unit="$UNIT" --setenv=WIFI_IF="$WIFI_IF" bash "$SELF" "$@"
}

start_ap() {   # start_ap <ap-uuid>
  local poging
  for poging in 1 2 3; do
    if nmcli --wait 30 con up "$1" >>"$LOG" 2>&1; then
      log "Accesspoint '$(veld "$1" 802-11-wireless.ssid)' is actief."; return 0
    fi
    log "Accesspoint starten mislukt (poging ${poging})."; sleep 3
  done
  log "Accesspoint start niet. Herstart de Pi, of log in via ethernet."; return 1
}

cmd_wifi() {
  local ssid="${1:-}" ap profiel wachtwoord=""
  [[ -n "$ssid" ]] || { gebruik; exit 1; }
  ap="$(ap_profiel)"
  profiel="$(zoek_profielen infrastructure "$ssid" | head -n1)"

  if [[ -n "$profiel" ]]; then
    [[ "$(veld "$profiel" 802-11-wireless-security.key-mgmt)" != "wpa-eap" ]] || stop "'$ssid' vraagt om een gebruikersnaam (zoals eduroam). Dat ondersteunt dit script niet."
    read -rsp "Wachtwoord voor '$ssid' (Enter = opgeslagen wachtwoord): " wachtwoord; echo
  else
    read -rsp "Wachtwoord voor '$ssid' (Enter = open netwerk): " wachtwoord; echo
  fi
  [[ -z "$wachtwoord" ]] || (( ${#wachtwoord} >= 8 && ${#wachtwoord} <= 63 )) || stop "een wifi-wachtwoord heeft 8 tot 63 tekens."

  if [[ -z "$profiel" ]]; then
    profiel="$(cat /proc/sys/kernel/random/uuid)"
    nmcli con add type wifi ifname "$WIFI_IF" con-name "wifi-$ssid" ssid "$ssid" \
      connection.uuid "$profiel" 802-11-wireless.powersave 2 >/dev/null
  fi
  # Nooit automatisch verbinden: na een herstart moet het accesspoint terugkomen.
  nmcli con modify "$profiel" connection.autoconnect no
  if [[ -n "$wachtwoord" ]]; then
    nmcli con modify "$profiel" wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$wachtwoord"
  fi

  start_wissel _verbind "$profiel" "$ap"
  cat <<TXT

De Pi verbindt nu met '$ssid'. Een SSH-verbinding via het accesspoint valt weg.
  Gelukt:   verbind de laptop ook met '$ssid' en log in op het nieuwe IP-adres van de Pi.
            Je vindt dat adres in de router, bij apparaat '$(hostname)'.
  Mislukt:  binnen ongeveer 2 minuten verschijnt het accesspoint '$(veld "$ap" 802-11-wireless.ssid)' weer.
            Log daar in en bekijk de oorzaak met: sudo $0 status
Terug naar het accesspoint: sudo $0 ap   (of herstart de Pi)
TXT
}

cmd_ap() {
  local ap; ap="$(ap_profiel)"
  if [[ "$(actief_uuid)" == "$ap" ]]; then echo "Het accesspoint is al actief."; return; fi
  start_wissel _ap "$ap"
  echo "De Pi start het accesspoint '$(veld "$ap" 802-11-wireless.ssid)'. Een SSH-verbinding via wifi valt weg."
  echo "Verbind de laptop daarna met dat netwerk en log in met: ssh ${SUDO_USER:-student}@10.42.0.1"
}

cmd_status() {
  local uuid; uuid="$(actief_uuid)"
  if [[ -z "$uuid" ]]; then echo "Modus:     geen wifi-verbinding op $WIFI_IF"
  else
    if [[ "$(veld "$uuid" 802-11-wireless.mode)" == "ap" ]]; then echo "Modus:     accesspoint"
    else echo "Modus:     verbonden met een wifi-netwerk"; fi
    echo "Netwerk:   $(veld "$uuid" 802-11-wireless.ssid)"
    echo "IP-adres:  $(ip_adres)"
  fi
  if [[ -s "$LOG" ]]; then echo; echo "Laatste meldingen ($LOG):"; tail -n 8 "$LOG"; fi
}

taak_verbind() {   # achtergrondtaak: _verbind <wifi-uuid> <ap-uuid>
  local ssid; ssid="$(veld "$1" 802-11-wireless.ssid)"
  # Wat er ook misgaat: zonder verbinding komt het accesspoint terug.
  trap 'log "Terug naar het accesspoint."; start_ap "'"$2"'"' EXIT
  log "Verbinden met '$ssid'..."
  sleep 3   # geef de SSH-sessie tijd om de uitleg te tonen
  local poging
  for poging in 1 2; do
    if nmcli --wait 40 con up "$1" >>"$LOG" 2>&1; then
      trap - EXIT
      log "Verbonden met '$ssid', IP-adres $(ip_adres)."; return 0
    fi
    log "Verbinden met '$ssid' mislukt (poging ${poging}). Klopt de naam en het wachtwoord, en is het netwerk in bereik?"
    if (( poging == 1 )); then   # tweede poging: accesspoint echt uit en opnieuw scannen
      nmcli --wait 10 con down "$2" >/dev/null 2>&1 || true
      sleep 2
      nmcli dev wifi rescan ifname "$WIFI_IF" >/dev/null 2>&1 || true
      sleep 5
    fi
  done
  return 1
}

[[ $EUID -eq 0 ]] || { gebruik; stop "start met sudo."; }
case "${1:-}" in
  wifi)     cmd_wifi "${2:-}" ;;
  ap)       cmd_ap ;;
  status)   cmd_status ;;
  _verbind) taak_verbind "$2" "$3" ;;
  _ap)      log "Accesspoint starten..."; sleep 3; start_ap "$2" ;;
  *)        gebruik; exit 1 ;;
esac
