#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/setup_environment.sh"

DRIVE_MODE="${1:-differential}" # differential | ackermann

if ! command -v ros2 >/dev/null 2>&1; then
    echo "[ICV] ERROR: ROS 2 is required for real robot mode."
    echo "[ICV] Install ROS 2 Lyrical (Ubuntu 26.04) and build with scripts/build_project.sh first."
    exit 1
fi

if [ ! -f "${ICV_PROJECT_ROOT}/install/setup.bash" ]; then
    echo "[ICV] Workspace not built yet. Running scripts/build_project.sh..."
    "${SCRIPT_DIR}/build_project.sh"
    # shellcheck disable=SC1091
    source "${ICV_PROJECT_ROOT}/install/setup.bash"
fi

echo "[ICV] SAFETY REMINDER:"
echo "      1. Keep the Limo Pro wheels lifted or in a clear area."
echo "      2. Keep the physical emergency stop accessible."
echo "      3. Verify g923_config.yaml is calibrated (calibrated: true)."
echo "[ICV] Starting REAL ROBOT teleoperation (drive_mode=${DRIVE_MODE})..."

exec ros2 launch icv_teleop teleoperation.launch.py \
    operating_mode:=real_robot \
    drive_mode:="${DRIVE_MODE}" \
    launch_dashboard:=true
