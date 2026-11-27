#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/setup_environment.sh"

echo "[ICV] Starting Logitech G923 Hardware Inspector & Calibration..."
exec python3 -m icv_teleop.input_calibration "$@"
