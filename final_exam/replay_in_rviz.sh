#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAGS_ROOT="${REPO_DIR}/final_exam/bags"
RATE="${1:-1.0}"

set +u
source /opt/ros/humble/setup.bash
source "${REPO_DIR}/install/setup.bash"
set -u

BAG_PATH="$(ls -dt "${BAGS_ROOT}"/sepang_* 2>/dev/null | head -n 1 || true)"
if [[ -z "${BAG_PATH}" || ! -d "${BAG_PATH}" ]]; then
    echo "No bag directory found under ${BAGS_ROOT}."
    exit 1
fi

RVIZ_CFG="${REPO_DIR}/src/f1tenth_gym_ros/launch/chanchal.rviz"
echo "Launching RViz2 and replaying ${BAG_PATH} at rate=${RATE}..."
rviz2 -d "${RVIZ_CFG}" >/dev/null 2>&1 &
RVIZ_PID=$!
python3 "${REPO_DIR}/src/f1tenth_gym_ros/launch/set_rviz_title.py" "chanchal" >/dev/null 2>&1 &
TITLE_PID=$!
trap 'kill "${RVIZ_PID}" "${TITLE_PID}" 2>/dev/null || true' EXIT INT TERM
sleep 3

ros2 bag play "${BAG_PATH}" --rate "${RATE}"
