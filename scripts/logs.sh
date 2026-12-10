#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
services=(bridge)
if docker ps --format '{{.Names}}' | grep -qx 'ugv_rover_camera'; then
  services+=(camera)
fi
exec docker compose --profile camera logs -f --tail=100 "${services[@]}"
