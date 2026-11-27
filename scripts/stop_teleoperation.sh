#!/usr/bin/env bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${SCRIPT_DIR}/setup_environment.sh" >/dev/null 2>&1 || true

echo "[ICV] Stopping teleoperation processes safely..."
if command -v ros2 >/dev/null 2>&1; then
    ros2 topic pub --once /safety/gui_estop std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1 || true
    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" >/dev/null 2>&1 || true
fi

pkill -f "icv_teleop" 2>/dev/null || true
pkill -f "simulation.simulation_controller" 2>/dev/null || true
pkill -f "teleoperation.launch.py" 2>/dev/null || true
echo "[ICV] Teleoperation stopped."
