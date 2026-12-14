#!/usr/bin/env bash
set -euo pipefail

CHALLENGE="${1:-2}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FINAL_DIR="${REPO_DIR}/final_exam"
STAMP="$(date +%Y%m%d_%H%M%S)"
if [[ "${CHALLENGE}" == "1" ]]; then
  BAG_DIR="${FINAL_DIR}/bags/sepang_challenge1_static_${STAMP}"
  SIM_LOG="${FINAL_DIR}/logs/challenge1_sim.log"
  BAG_LOG="${FINAL_DIR}/logs/challenge1_bag.log"
  DESC="Challenge 1 (Sepang + 5 static obstacles, 1 car)"
else
  BAG_DIR="${FINAL_DIR}/bags/sepang_4cars_${STAMP}"
  SIM_LOG="${FINAL_DIR}/logs/four_car_sim.log"
  BAG_LOG="${FINAL_DIR}/logs/four_car_bag.log"
  DESC="Challenge 2 (Sepang 4 cars spaced 5m apart, ego at rear)"
fi
LOG_DIR="${FINAL_DIR}/logs"
mkdir -p "${FINAL_DIR}/bags" "${LOG_DIR}"

set +u
source /opt/ros/humble/setup.bash
set -u
cd "${REPO_DIR}"
echo "[1/4] Building packages for ${DESC}..."
colcon build --packages-select f1tenth_gym_ros controllers
set +u
source "${REPO_DIR}/install/setup.bash"
set -u

LAUNCH_PID=''
BAG_PID=''
cleanup() {
  echo 'Stopping recording and simulation...'
  if [[ -n "${BAG_PID}" ]] && kill -0 "${BAG_PID}" 2>/dev/null; then
    kill -INT "${BAG_PID}" 2>/dev/null || true
    wait "${BAG_PID}" 2>/dev/null || true
  fi
  if [[ -n "${LAUNCH_PID}" ]] && kill -0 "${LAUNCH_PID}" 2>/dev/null; then
    kill -INT "${LAUNCH_PID}" 2>/dev/null || true
    wait "${LAUNCH_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

echo "[2/4] Launching ${DESC}..."
ros2 launch f1tenth_gym_ros gym_bridge_launch.py challenge:="${CHALLENGE}" >"${SIM_LOG}" 2>&1 &
LAUNCH_PID=$!
sleep 12

if ! kill -0 "${LAUNCH_PID}" 2>/dev/null; then
  echo "Launch exited. See ${SIM_LOG}"
  tail -80 "${SIM_LOG}"
  exit 1
fi

echo '[3/4] Recording all ROS 2 topics...'
ros2 bag record -a -o "${BAG_DIR}" >"${BAG_LOG}" 2>&1 &
BAG_PID=$!
sleep 3

echo '[4/4] Simulation is running. Lap timer is inside launch.'
echo "Bag output: ${BAG_DIR}"
echo 'Waiting for 10 clean laps. Press Ctrl+C any time to stop safely.'
last_line=0
while kill -0 "${LAUNCH_PID}" 2>/dev/null; do
  current_line=$(wc -l < "${SIM_LOG}")
  if (( current_line > last_line )); then
    sed -n "$((last_line + 1)),${current_line}p" "${SIM_LOG}"
    last_line=${current_line}
  fi
  if grep -q 'SUCCESS:' "${SIM_LOG}"; then
    echo '10 consecutive collision-free laps reported. Finalizing ROS bag...'
    sleep 5
    break
  fi
  sleep 2
done
