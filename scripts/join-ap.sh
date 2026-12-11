#!/usr/bin/env bash
# Join the access point run by ugv_rover_teleop on the operator Pi.
#
# The teleop Pi hosts the network. This rover is a client. The bridge container
# uses the host network, so once this radio has an address the same ROS 2
# topics are visible on both machines.
#
#   bash scripts/join-ap.sh up
#   bash scripts/join-ap.sh status
#   bash scripts/join-ap.sh down
#
# Settings live in config/rover-ap.env. Keep them aligned with the teleop repo.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONFIG="${ROOT}/config/rover-ap.env"

usage() {
  cat <<EOF
Usage: bash scripts/join-ap.sh up|down|status

  up      Connect this rover to the teleop access point
  down    Disconnect and stop reconnecting at boot
  status  Show the Wi-Fi client and its address

SSID and password come from config/rover-ap.env. The teleop Pi has to be
running bash scripts/rover-ap.sh up before this will associate.
EOF
}

as_root() {
  if [[ "$(id -u)" -eq 0 ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

load_config() {
  local preset_ssid="${AP_SSID-}"
  local preset_pass="${AP_PASSWORD-}"
  local preset_iface="${AP_IFACE-}"
  local preset_domain="${ROS_DOMAIN_ID-}"
  if [[ -f "$CONFIG" ]]; then
    # shellcheck disable=SC1090
    source "$CONFIG"
  fi
  [[ -n "$preset_ssid" ]] && AP_SSID="$preset_ssid"
  [[ -n "$preset_pass" ]] && AP_PASSWORD="$preset_pass"
  [[ -n "$preset_iface" ]] && AP_IFACE="$preset_iface"
  [[ -n "$preset_domain" ]] && ROS_DOMAIN_ID="$preset_domain"

  : "${AP_IFACE:=}"
  : "${AP_SSID:=rm-d2-host}"
  : "${AP_PASSWORD:=rm-d2-host}"
  : "${AP_COUNTRY:=DE}"
  : "${AP_CON_NAME:=rm-d2-host}"
  : "${ROS_DOMAIN_ID:=0}"
}

require_nm() {
  if ! command -v nmcli >/dev/null 2>&1; then
    echo "NetworkManager (nmcli) is not installed." >&2
    exit 1
  fi
  if ! nmcli -t -f RUNNING general status | grep -qx running; then
    echo "NetworkManager is not running." >&2
    exit 1
  fi
}

check_password() {
  local n="${#AP_PASSWORD}"
  if [[ "$n" -lt 8 || "$n" -gt 63 ]]; then
    echo "AP_PASSWORD must be 8 to 63 characters (WPA2)." >&2
    exit 1
  fi
}

pick_iface() {
  if [[ -n "$AP_IFACE" ]]; then
    if ! ip link show "$AP_IFACE" >/dev/null 2>&1; then
      echo "Wi-Fi interface ${AP_IFACE} does not exist." >&2
      return 1
    fi
    printf '%s\n' "$AP_IFACE"
    return 0
  fi
  local dev type
  while IFS=: read -r dev type; do
    [[ "$type" == "wifi" && -n "$dev" && "$dev" != p2p-* ]] || continue
    printf '%s\n' "$dev"
    return 0
  done < <(nmcli -t -f DEVICE,TYPE device)
  echo "No Wi-Fi device found." >&2
  return 1
}

raise_txpower() {
  local iface="$1"
  if ! command -v iw >/dev/null 2>&1; then
    echo "iw is not installed, so the transmit power on ${iface} was left as it is."
    return 0
  fi
  local before after mbm
  before="$(iw dev "$iface" info 2>/dev/null | awk '/txpower/ {print $2; exit}')"
  for mbm in 3100 3000 2700 2300; do
    if as_root iw dev "$iface" set txpower fixed "$mbm" >/dev/null 2>&1; then
      after="$(iw dev "$iface" info 2>/dev/null | awk '/txpower/ {print $2; exit}')"
      echo "Transmit power on ${iface}: ${before:-unknown} dBm before, ${after:-unknown} dBm now."
      return 0
    fi
  done
  echo "Transmit power on ${iface} stayed at ${before:-unknown} dBm. The driver rejected a higher setting."
}

set_country() {
  local current
  current="$(cat /sys/module/cfg80211/parameters/ieee80211_regdom 2>/dev/null || echo unset)"
  if [[ "$current" != "00" && "$current" != "unset" ]]; then
    return 0
  fi
  if command -v iw >/dev/null 2>&1; then
    as_root iw reg set "$AP_COUNTRY"
    return 0
  fi
  echo "Wi-Fi country is unset. If the access point is invisible: sudo apt install iw && sudo iw reg set ${AP_COUNTRY}"
}

configure_profile() {
  local iface="$1"
  as_root nmcli connection modify "$AP_CON_NAME" \
    connection.interface-name "$iface" \
    connection.autoconnect yes \
    connection.autoconnect-priority 100 \
    802-11-wireless.ssid "$AP_SSID" \
    802-11-wireless.mode infrastructure \
    802-11-wireless.powersave 2 \
    802-11-wireless-security.key-mgmt wpa-psk \
    802-11-wireless-security.psk "$AP_PASSWORD" \
    ipv4.method auto \
    ipv6.method disabled
}

wait_for_address() {
  local iface="$1"
  local i addr
  for i in $(seq 1 40); do
    addr="$(ip -4 -o addr show dev "$iface" 2>/dev/null | awk '{print $4; exit}')"
    if [[ -n "$addr" ]]; then
      printf '%s\n' "$addr"
      return 0
    fi
    sleep 0.5
  done
  echo "${iface} associated but received no IPv4 address." >&2
  nmcli -f IN-USE,SSID,SIGNAL,SECURITY device wifi list ifname "$iface" || true
  return 1
}

cmd_up() {
  require_nm
  check_password
  local iface addr
  if ! iface="$(pick_iface)"; then
    exit 1
  fi
  echo "Joining ${AP_SSID} on ${iface}."
  set_country
  as_root nmcli radio wifi on
  as_root rfkill unblock wifi || true
  as_root nmcli device wifi rescan ifname "$iface" || true

  if nmcli connection show "$AP_CON_NAME" >/dev/null 2>&1; then
    configure_profile "$iface"
    as_root nmcli connection up "$AP_CON_NAME"
  else
    as_root nmcli device wifi connect "$AP_SSID" \
      password "$AP_PASSWORD" \
      ifname "$iface" \
      name "$AP_CON_NAME"
    configure_profile "$iface"
    as_root nmcli connection up "$AP_CON_NAME"
  fi

  if ! addr="$(wait_for_address "$iface")"; then
    exit 1
  fi
  raise_txpower "$iface"
  echo "Connected to ${AP_SSID} at ${addr}."
  ip -4 route show dev "$iface" | sed 's/^/  /'
  echo "ROS_DOMAIN_ID ${ROS_DOMAIN_ID}. The bridge starts on boot. To start it now: bash scripts/up.sh"
}

cmd_down() {
  require_nm
  if nmcli connection show "$AP_CON_NAME" >/dev/null 2>&1; then
    as_root nmcli connection modify "$AP_CON_NAME" connection.autoconnect no || true
    as_root nmcli connection down "$AP_CON_NAME" || true
    echo "Disconnected from ${AP_SSID}. The profile is kept."
  else
    echo "No ${AP_CON_NAME} profile."
  fi
}

cmd_status() {
  require_nm
  local iface=""
  iface="$(pick_iface)" || true
  if nmcli connection show "$AP_CON_NAME" >/dev/null 2>&1; then
    nmcli -f NAME,DEVICE,STATE,TYPE connection show --active | sed -n '1p;/'"${AP_CON_NAME}"'/p' || true
    local bound
    bound="$(nmcli -g connection.interface-name connection show "$AP_CON_NAME")"
    echo "Profile ${AP_CON_NAME} for SSID ${AP_SSID} on ${bound:-any}."
    if [[ -n "$bound" ]]; then
      ip -4 -o addr show dev "$bound" 2>/dev/null | awk '{print "  " $4}' || true
      ip -4 route show dev "$bound" 2>/dev/null | sed 's/^/  /' || true
    fi
  else
    echo "Not configured. SSID in ${CONFIG} is ${AP_SSID}."
  fi
  if [[ -n "$iface" ]]; then
    echo "Visible networks on ${iface}:"
    nmcli -f IN-USE,SSID,SIGNAL,SECURITY device wifi list ifname "$iface" || true
  fi
}

main() {
  local cmd="${1:-}"
  case "$cmd" in
    up|down|status) ;;
    -h|--help|help|"") usage; exit 0 ;;
    *) usage; exit 2 ;;
  esac
  load_config
  if [[ "$(id -u)" -ne 0 ]]; then
    sudo -v
  fi
  case "$cmd" in
    up) cmd_up ;;
    down) cmd_down ;;
    status) cmd_status ;;
  esac
}

main "$@"
