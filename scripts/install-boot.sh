#!/usr/bin/env bash
# Enable the bridge on boot. A reboot then starts it, and it waits for the host.
# Run as the login user: bash scripts/install-boot.sh
set -euo pipefail

if [[ "${EUID}" -eq 0 ]]; then
  echo "Run this as the login user. The script calls sudo when it needs to."
  exit 1
fi

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
AP_CON_NAME="rm-d2-host"
if [[ -f "${ROOT}/config/rover-ap.env" ]]; then
  from_file="$(awk -F= '/^AP_CON_NAME=/{gsub(/["'\'' ]/, "", $2); print $2; exit}' "${ROOT}/config/rover-ap.env")"
  if [[ -n "${from_file}" ]]; then
    AP_CON_NAME="${from_file}"
  fi
fi

unit_tmp="$(mktemp)"
disp_tmp="$(mktemp)"
sed "s|@REPO@|${ROOT}|g" "${ROOT}/config/ugv-rover-bridge.service" > "${unit_tmp}"
sed "s|@CON@|${AP_CON_NAME}|g" "${ROOT}/config/ugv-rover-bridge.dispatcher" > "${disp_tmp}"

sudo mkdir -p /etc/NetworkManager/dispatcher.d
sudo cp "${unit_tmp}" /etc/systemd/system/ugv-rover-bridge.service
sudo cp "${disp_tmp}" /etc/NetworkManager/dispatcher.d/90-ugv-rover-bridge
rm -f "${unit_tmp}" "${disp_tmp}"
sudo chown root:root \
  /etc/systemd/system/ugv-rover-bridge.service \
  /etc/NetworkManager/dispatcher.d/90-ugv-rover-bridge
sudo chmod 644 /etc/systemd/system/ugv-rover-bridge.service
sudo chmod 755 /etc/NetworkManager/dispatcher.d/90-ugv-rover-bridge

sudo systemctl daemon-reload
sudo systemctl enable docker.service
sudo systemctl enable ugv-rover-bridge.service

echo "The bridge starts on boot, and again when ${AP_CON_NAME} gets an address."
echo "It waits for /cmd_vel and /joint_goals from the host."
echo "Reboot to use it, or start it now: sudo systemctl start ugv-rover-bridge"
