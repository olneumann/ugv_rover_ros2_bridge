#!/usr/bin/env bash
# Build and start the ROS 2 bridge container. The ESP UART is mapped to /dev/ugv.
# UGV_BOOT=1 (ugv-rover-bridge.service) waits for Docker, the access-point
# address, and the UART, then starts the image that is already built.
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ "${UGV_BOOT:-}" == 1 ]]; then
  echo "Boot: waiting for Docker."
  for _ in $(seq 1 90); do
    if docker info >/dev/null 2>&1; then
      break
    fi
    sleep 1
  done

  iface="wlan0"
  if [[ -f config/rover-ap.env ]]; then
    from_file="$(awk -F= '/^AP_IFACE=/{gsub(/["'\'' ]/, "", $2); print $2; exit}' config/rover-ap.env)"
    if [[ -n "${from_file}" ]]; then
      iface="${from_file}"
    fi
  fi
  if ip link show "${iface}" >/dev/null 2>&1; then
    echo "Boot: waiting for an IPv4 address on ${iface}."
    addr=""
    for _ in $(seq 1 90); do
      addr="$(ip -4 -o addr show dev "${iface}" 2>/dev/null | awk '{print $4; exit}')"
      if [[ -n "${addr}" ]]; then
        echo "Boot: ${iface} is ${addr}."
        break
      fi
      sleep 1
    done
    if [[ -z "${addr}" ]]; then
      echo "Boot: ${iface} has no IPv4 address yet. Starting the bridge anyway."
    fi
  else
    echo "Boot: ${iface} is not present. Starting the bridge without waiting for Wi-Fi."
  fi
fi

if ! docker info >/dev/null 2>&1; then
  echo "Docker is not usable by ${USER}."
  echo "Run: bash scripts/prepare-pi.sh"
  echo "Then log out and back in. Reboot as well if that script changed the UART."
  exit 1
fi

pick_serial() {
  local port="${UGV_SERIAL_PORT:-}"
  if [[ -z "${port}" ]]; then
    if [[ -e /dev/ttyAMA0 ]]; then
      port=/dev/ttyAMA0
    elif [[ -e /dev/serial0 ]]; then
      port=/dev/serial0
    else
      return 1
    fi
  fi
  if [[ -L "${port}" ]]; then
    port="$(readlink -f "${port}")"
  fi
  if [[ ! -e "${port}" ]]; then
    return 1
  fi
  UGV_SERIAL_PORT="${port}"
}

serial_tries=1
if [[ "${UGV_BOOT:-}" == 1 ]]; then
  serial_tries=90
  echo "Boot: waiting for the ESP UART."
fi
serial_ok=0
for _ in $(seq 1 "${serial_tries}"); do
  if pick_serial; then
    serial_ok=1
    break
  fi
  if [[ "${serial_tries}" -eq 1 ]]; then
    break
  fi
  sleep 1
done
if [[ "${serial_ok}" -ne 1 ]]; then
  echo "No GPIO UART found. Set UGV_SERIAL_PORT to the ESP device, for example /dev/ttyUSB0."
  ls -l /dev/ttyAMA* /dev/ttyS* /dev/ttyUSB* /dev/ttyACM* /dev/serial* 2>/dev/null || true
  exit 1
fi

export UGV_SERIAL_PORT

if [[ -z "${ROS_DOMAIN_ID:-}" && -f config/rover-ap.env ]]; then
  ROS_DOMAIN_ID="$(awk -F= '/^ROS_DOMAIN_ID=/{gsub(/["'\'' ]/, "", $2); print $2; exit}' config/rover-ap.env)"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ -z "${TELEOP_IP:-}" && -f config/rover-ap.env ]]; then
  TELEOP_IP="$(awk -F= '/^TELEOP_IP=/{gsub(/["'\'' ]/, "", $2); print $2; exit}' config/rover-ap.env)"
fi
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
if [[ -n "${TELEOP_IP:-}" ]]; then
  export ROS_STATIC_PEERS="${ROS_STATIC_PEERS:-$TELEOP_IP}"
fi
echo "ROS_DOMAIN_ID: ${ROS_DOMAIN_ID}"
echo "ROS discovery: ${ROS_AUTOMATIC_DISCOVERY_RANGE} peer ${ROS_STATIC_PEERS:-<subnet multicast>}"

if pgrep -f 'ugv_rpi/app.py' >/dev/null 2>&1; then
  echo "Stopping Waveshare app.py so it releases ${UGV_SERIAL_PORT}."
  if ! pkill -f 'ugv_rpi/app.py'; then
    echo "app.py is still running and owns the UART. Stop it, then run this again."
    exit 1
  fi
  sleep 0.5
fi

echo "ESP UART: ${UGV_SERIAL_PORT} -> /dev/ugv in the container"
if [[ "${UGV_BOOT:-}" == 1 ]] && docker image inspect ugv_rover_bridge:jazzy >/dev/null 2>&1; then
  echo "Boot: starting the existing image. The node waits for /cmd_vel and /joint_goals."
  docker compose up -d --no-build --force-recreate
else
  docker compose up -d --build
fi
echo "Bridge is starting. Logs: bash scripts/logs.sh"
echo "Topics: bash scripts/ros2.sh topic list"
