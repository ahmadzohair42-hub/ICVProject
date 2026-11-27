#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/setup_environment.sh"

cd "${ICV_PROJECT_ROOT}"

if ! command -v colcon >/dev/null 2>&1; then
    echo "[ICV] ERROR: 'colcon' is not installed or ROS 2 is not installed in /opt/ros/."
    echo "[ICV] On Ubuntu 26.04 (Resolute), install ROS 2 Lyrical & colcon with:"
    echo "      sudo apt update && sudo apt install -y ros-lyrical-ros-base ros-lyrical-joy python3-colcon-common-extensions"
    exit 1
fi

if [ -d "${ICV_PROJECT_ROOT}/.venv" ] && [ ! -f "${ICV_PROJECT_ROOT}/.venv/COLCON_IGNORE" ]; then
    touch "${ICV_PROJECT_ROOT}/.venv/COLCON_IGNORE"
fi

echo "[ICV] Building icv_teleop with colcon..."
colcon build --packages-select icv_teleop --symlink-install
echo "[ICV] Build completed. Overlay ready at ${ICV_PROJECT_ROOT}/install/setup.bash"
