#!/usr/bin/env bash
# Stop the bridge. The node writes a wheel-stop line before the port closes.
set -euo pipefail
cd "$(dirname "$0")/.."
docker compose down
