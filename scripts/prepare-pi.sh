#!/usr/bin/env bash
# One-time setup on the Raspberry Pi that has the ESP32 on its UART.
# Run as the login user: bash scripts/prepare-pi.sh
set -euo pipefail

if [[ "${EUID}" -eq 0 ]]; then
  echo "Run this as the login user. The script calls sudo when it needs to."
  exit 1
fi

if ! command -v docker >/dev/null 2>&1; then
  echo "Installing Docker."
  curl -fsSL https://get.docker.com | sudo sh
fi

sudo usermod -aG docker "${USER}"

if command -v raspi-config >/dev/null 2>&1; then
  # Login shell off, UART hardware on. A getty on the header UART steals the ESP.
  sudo raspi-config nonint do_serial_cons 1 || true
  sudo raspi-config nonint do_serial_hw 0 || true
  echo "Serial console disabled and UART hardware enabled."
  echo "Confirm after reboot with: grep -n console /boot/firmware/cmdline.txt || grep -n console /boot/cmdline.txt"
else
  echo "raspi-config is not installed."
  echo "In sudo raspi-config: Interface Options, Serial Port, login shell No, hardware Yes."
fi

if crontab -l >/dev/null 2>&1 && crontab -l | grep -q 'ugv_rpi/app.py'; then
  { crontab -l | grep -v 'ugv_rpi/app.py'; echo "# ugv_rover_ros2_bridge owns the ESP UART"; } | crontab -
  echo "Removed ugv_rpi/app.py from crontab so it does not take the UART after reboot."
fi

if pgrep -f 'ugv_rpi/app.py' >/dev/null 2>&1; then
  pkill -f 'ugv_rpi/app.py' || true
  echo "Stopped the running Waveshare app.py."
fi

# A ros2() function in ~/.bashrc runs the CLI inside the bridge container,
# so an interactive shell can use `ros2 topic list` directly.
repo_root="$(cd "$(dirname "$0")/.." && pwd)"
bashrc="${HOME}/.bashrc"
begin="# >>> ugv_rover_ros2_bridge ros2 cli >>>"
end="# <<< ugv_rover_ros2_bridge ros2 cli <<<"
old_begin="# >>> ugv_rover_ros2 ros2 cli >>>"
old_end="# <<< ugv_rover_ros2 ros2 cli <<<"
tmp="$(mktemp)"
if [[ -f "${bashrc}" ]]; then
  awk -v begin="${begin}" -v end="${end}" -v old_begin="${old_begin}" -v old_end="${old_end}" '
    $0 == begin || $0 == old_begin { skip = 1; next }
    $0 == end || $0 == old_end { skip = 0; next }
    !skip { print }
  ' "${bashrc}" > "${tmp}"
else
  : > "${tmp}"
fi
cat >> "${tmp}" <<EOF
${begin}
# ros2 CLI inside the ugv_rover_bridge container. The container must be running.
ros2() {
  local tty_flag=()
  if [[ ! -t 0 ]]; then
    tty_flag=(-T)
  fi
  docker compose -f '${repo_root}/docker-compose.yml' exec "\${tty_flag[@]}" bridge \\
    bash -lc 'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && exec ros2 "\$@"' \\
    ros2 "\$@"
}
${end}
EOF
mv "${tmp}" "${bashrc}"
echo "Added a ros2 command to ${bashrc}. Open a new shell, then: ros2 topic list"

bash "${repo_root}/scripts/install-boot.sh"

echo
echo "Log out and back in so the docker group applies, then reboot so the UART change applies."
echo "That reboot starts the bridge. It waits for /cmd_vel and /joint_goals from the host."
