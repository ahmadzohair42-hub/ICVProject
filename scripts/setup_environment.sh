#!/usr/bin/env bash
# Source available ROS 2 distribution, project install overlay, and local Python venv.
# Designed to work inside VS Code integrated terminals without inheriting parent env.

ICV_PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ICV_PROJECT_ROOT

# Detect installed ROS 2 distribution (Ubuntu 26.04 targets ROS 2 Lyrical)
ROS_SETUP=""
for distro in lyrical kilted jazzy humble rolling; do
    if [ -f "/opt/ros/${distro}/setup.bash" ]; then
        ROS_SETUP="/opt/ros/${distro}/setup.bash"
        export ICV_ROS_DISTRO="${distro}"
        break
    fi
done

_icv_had_u=0
case "$-" in *u*) _icv_had_u=1 ;; esac
set +u

if [ -n "${ROS_SETUP}" ]; then
    # shellcheck disable=SC1090
    source "${ROS_SETUP}"
    echo "[ICV] Sourced ROS 2 (${ICV_ROS_DISTRO}) from ${ROS_SETUP}"
else
    echo "[ICV] Note: No /opt/ros/<distro>/setup.bash found; standalone simulation/tests remain available."
fi

if [ -f "${ICV_PROJECT_ROOT}/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${ICV_PROJECT_ROOT}/install/setup.bash"
    echo "[ICV] Sourced workspace overlay: ${ICV_PROJECT_ROOT}/install/setup.bash"
fi

if [ -d "${ICV_PROJECT_ROOT}/.venv" ]; then
    # shellcheck disable=SC1091
    source "${ICV_PROJECT_ROOT}/.venv/bin/activate"
    echo "[ICV] Activated Python venv: ${ICV_PROJECT_ROOT}/.venv"
fi

[ "${_icv_had_u}" -eq 1 ] && set -u
unset _icv_had_u

export PYTHONPATH="${ICV_PROJECT_ROOT}/src:${ICV_PROJECT_ROOT}:${PYTHONPATH:-}"
