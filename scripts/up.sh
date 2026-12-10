#!/usr/bin/env bash
# Build and start the ROS 2 bridge container. The ESP UART is mapped to /dev/ugv.
set -euo pipefail
cd "$(dirname "$0")/.."

if ! docker info >/dev/null 2>&1; then
  echo "Docker is not usable by ${USER}."
  echo "Run: bash scripts/prepare-pi.sh"
  echo "Then log out and back in. Reboot as well if that script changed the UART."
  exit 1
fi

if [[ -z "${UGV_SERIAL_PORT:-}" ]]; then
  if [[ -e /dev/ttyAMA0 ]]; then
    UGV_SERIAL_PORT=/dev/ttyAMA0
  elif [[ -e /dev/serial0 ]]; then
    UGV_SERIAL_PORT=/dev/serial0
  else
    echo "No GPIO UART found. Set UGV_SERIAL_PORT to the ESP device, for example /dev/ttyUSB0."
    ls -l /dev/ttyAMA* /dev/ttyS* /dev/ttyUSB* /dev/ttyACM* /dev/serial* 2>/dev/null || true
    exit 1
  fi
fi

if [[ -L "${UGV_SERIAL_PORT}" ]]; then
  UGV_SERIAL_PORT="$(readlink -f "${UGV_SERIAL_PORT}")"
fi

if [[ ! -e "${UGV_SERIAL_PORT}" ]]; then
  echo "Serial device ${UGV_SERIAL_PORT} does not exist."
  exit 1
fi

export UGV_SERIAL_PORT

if [[ -z "${ROS_DOMAIN_ID:-}" && -f config/rover-ap.env ]]; then
  ROS_DOMAIN_ID="$(awk -F= '/^ROS_DOMAIN_ID=/{gsub(/["'\'']/, "", $2); print $2; exit}' config/rover-ap.env)"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ -z "${TELEOP_IP:-}" && -f config/rover-ap.env ]]; then
  TELEOP_IP="$(awk -F= '/^TELEOP_IP=/{gsub(/["'\'']/, "", $2); print $2; exit}' config/rover-ap.env)"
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
docker compose up -d --build
echo "Bridge is starting. Logs: bash scripts/logs.sh"
echo "Topics: bash scripts/ros2.sh topic list"
