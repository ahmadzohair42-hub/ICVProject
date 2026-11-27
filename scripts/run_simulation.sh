#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/setup_environment.sh"

MODE="${1:-auto}" # auto | dashboard | ros | headless
SCENARIO="${2:-slalom}"

if [ "${MODE}" = "headless" ]; then
    echo "[ICV] Starting headless isolated simulation (${SCENARIO})..."
    exec python3 -m simulation.simulation_controller --scenario "${SCENARIO}" --duration 0
elif [ "${MODE}" = "ros" ] || { [ "${MODE}" = "auto" ] && command -v ros2 >/dev/null 2>&1 && [ -f "${ICV_PROJECT_ROOT}/install/setup.bash" ]; }; then
    echo "[ICV] Launching full ROS 2 simulation pipeline (isolated /sim/cmd_vel)..."
    exec ros2 launch icv_teleop teleoperation.launch.py operating_mode:=simulation sim_scenario:="${SCENARIO}" launch_dashboard:=true
else
    echo "[ICV] Launching standalone PySide6 simulation dashboard (no physical robot commands)..."
    exec python3 -m icv_teleop.teleop_dashboard --mode sim
fi
