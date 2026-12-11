#!/usr/bin/env bash
# Build and start the ROS 2 bridge container. The ESP UART is mapped to /dev/ugv.
# When a V4L2 camera is present, the camera container starts on the same graph.
# UGV_BOOT=1 (ugv-rover-bridge.service) waits for Docker, the access-point
# address, and the UART, then starts the images that are already built.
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

write_one_camera() {
  local file="config/camera-devices.yml" host_dev="$1"
  cat > "$file" << EOF
services:
  camera:
    devices:
      - ${host_dev}:/dev/video0
EOF
}

write_camera_devices() {
  # Prefer the node that actually delivers JPEG. /dev/video37 and the other
  # high numbers on a Pi are the codec and the ISP, not the rover camera.
  local file="config/camera-devices.yml" chosen reason real base
  local -A seen=()
  local count=0
  if [[ -n "${UGV_CAMERA_DEVICE:-}" ]]; then
    chosen="${UGV_CAMERA_DEVICE}"
  else
    chosen="$(
      PYTHONPATH=src/ugv_rover_camera python3 -c 'from ugv_rover_camera.capture import choose_mjpeg_device; print(choose_mjpeg_device())'
    )"
  fi
  if [[ -n "${chosen}" && -e "${chosen}" ]]; then
    write_one_camera "${chosen}"
    echo "Camera: ${chosen} -> /dev/video0"
    return 0
  fi
  reason="$(
    PYTHONPATH=src/ugv_rover_camera python3 -c 'from ugv_rover_camera.capture import choose_mjpeg_device; choose_mjpeg_device(); print(choose_mjpeg_device.last_error)'
  )"
  echo "No JPEG camera opened on the host. ${reason}"
  {
    echo "services:"
    echo "  camera:"
    echo "    devices:"
    shopt -s nullglob
    for dev in /dev/video*; do
      real="$(readlink -f "$dev")"
      [[ -c "$real" ]] || continue
      if [[ -n "${seen[$real]:-}" ]]; then
        continue
      fi
      seen[$real]=1
      base="$(basename "$real")"
      printf '      - %s:/dev/%s\n' "$real" "$base"
      count=$((count + 1))
    done
    shopt -u nullglob
  } > "$file"
  [[ "$count" -gt 0 ]]
}

pick_camera() {
  local port="${UGV_CAMERA_DEVICE:-}"
  if [[ -n "${port}" ]]; then
    if [[ -L "${port}" ]]; then
      port="$(readlink -f "${port}")"
    fi
    if [[ ! -e "${port}" ]]; then
      echo "UGV_CAMERA_DEVICE ${port} is missing."
      return 1
    fi
    UGV_CAMERA_DEVICE="${port}"
  fi
  if ! write_camera_devices; then
    return 1
  fi
  UGV_CAMERA_DEVICE="${UGV_CAMERA_DEVICE:-/dev/video0}"
}

camera_profile=()
if [[ "${UGV_CAMERA_ENABLE:-true}" == "false" || "${UGV_CAMERA_ENABLE:-true}" == "0" ]]; then
  echo "Camera container off (UGV_CAMERA_ENABLE)."
elif pick_camera; then
  export UGV_CAMERA_DEVICE
  camera_profile=(--profile camera)
else
  echo "No V4L2 camera found. The image topic stays off until a device is present."
  echo "Set UGV_CAMERA_DEVICE to the capture node, for example /dev/video0."
fi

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
compose_files=(-f docker-compose.yml)
if [[ -d /dev/snd ]]; then
  cat > config/sound-devices.yml << 'EOF'
services:
  bridge:
    devices:
      - /dev/snd:/dev/snd
EOF
  compose_files+=(-f config/sound-devices.yml)
  echo "Speakers: /dev/snd. A light toggle plays rover_detected.mp3."
else
  echo "No /dev/snd. The light toggle still switches the lamps, without the clip."
fi
bridge_args=(up -d)
if [[ "${UGV_BOOT:-}" == 1 ]] && docker image inspect ugv_rover_bridge:jazzy >/dev/null 2>&1; then
  bridge_args+=(--no-build --force-recreate)
  echo "Boot: starting the existing bridge image. The node waits for /cmd_vel and /joint_goals."
else
  bridge_args+=(--build)
fi
docker compose "${compose_files[@]}" "${bridge_args[@]}" bridge

if [[ ${#camera_profile[@]} -gt 0 ]]; then
  # The camera image carries OpenCV, so the page can draw the same overlay as ugv_rpi.
  cam_args=(-f docker-compose.yml -f config/camera-devices.yml --profile camera up -d --force-recreate)
  if [[ "${UGV_BOOT:-}" == 1 ]] && docker image inspect ugv_rover_camera:jazzy >/dev/null 2>&1; then
    cam_args+=(--no-build)
  else
    cam_args+=(--build)
  fi
  if ! docker compose "${cam_args[@]}" camera; then
    echo "Camera container failed to start. The bridge is still up."
  else
    page_iface="wlan0"
    if [[ -f config/rover-ap.env ]]; then
      from_file="$(awk -F= '/^AP_IFACE=/{gsub(/["'\'' ]/, "", $2); print $2; exit}' config/rover-ap.env)"
      if [[ -n "${from_file}" ]]; then
        page_iface="${from_file}"
      fi
    fi
    page_port="$(awk '$1 == "page_port:" { print $2; exit }' src/ugv_rover_camera/config/camera.yaml)"
    page_port="${page_port:-8080}"
    page_addr="$(ip -4 -o addr show dev "${page_iface}" 2>/dev/null | awk '{print $4; exit}')"
    page_addr="${page_addr%%/*}"
    if [[ -n "${page_addr}" ]]; then
      echo "Camera page: http://${page_addr}:${page_port}/ on the rover access point."
    else
      echo "Camera page: port ${page_port} on this Pi. Join the rover access point and open that address."
    fi
  fi
fi
build_autonomy() {
  if [[ ! -f Dockerfile.autonomy ]]; then
    echo "Autonomy: Dockerfile.autonomy is missing. The follow container is not built."
    return
  fi
  if [[ "${UGV_BOOT:-}" == 1 ]] && docker image inspect ugv_rover_autonomy:jazzy >/dev/null 2>&1; then
    echo "Boot: autonomy image is already built. Start on the camera page runs it on this rover."
    return
  fi
  echo "Building ugv_rover_autonomy:jazzy. It stays stopped until Start on the camera page."
  docker build -f Dockerfile.autonomy -t ugv_rover_autonomy:jazzy .
}

build_autonomy

echo "Bridge is starting. Logs: bash scripts/logs.sh"
echo "Topics: bash scripts/ros2.sh topic list"
