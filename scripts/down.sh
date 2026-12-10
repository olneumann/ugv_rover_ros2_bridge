#!/usr/bin/env bash
# Stop the bridge. The node writes a wheel-stop line before the port closes.
# The boot service stays enabled, so the next reboot starts the bridge again.
set -euo pipefail
cd "$(dirname "$0")/.."

# systemd ExecStop sets INVOCATION_ID. A manual run stops that unit, which
# calls this script again for the container.
if [[ -z "${INVOCATION_ID:-}" ]]; then
  state="$(systemctl is-active ugv-rover-bridge.service 2>/dev/null || true)"
  if [[ "${state}" == "active" || "${state}" == "activating" ]]; then
    sudo systemctl stop ugv-rover-bridge.service
    exit 0
  fi
fi

docker compose --profile camera down
