#!/usr/bin/env bash
# Headless pplanner exploration demo: roscore + toy simulator + pplanner node,
# then the start_to_explore service; prints "[demo] RESULT: PASS|FAIL".
set -u

DURATION="${DEMO_DURATION:-240}"
MIN_AREA="${DEMO_MIN_AREA:-60}"
OUT_DIR="${DEMO_OUTPUT_DIR:-$(mktemp -d -t pplanner_demo.XXXXXX)}"
mkdir -p "${OUT_DIR}"
export ROS_LOG_DIR="${OUT_DIR}/ros_log"

# shellcheck disable=SC1091
source "${HOME}/pplanner_ws/devel/setup.bash"
CONFIG="$(rospack find pplanner)/config/pplanner_settings_simulator.yaml"

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done
}
trap cleanup EXIT

echo "[demo] output dir: ${OUT_DIR}"
roscore -p 11311 > "${OUT_DIR}/roscore.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 1 30); do rosparam list > /dev/null 2>&1 && break; sleep 1; done

rosparam load "${CONFIG}"

python3 -u /usr/local/bin/toy_sim.py _output_dir:="${OUT_DIR}" > "${OUT_DIR}/toy_sim.log" 2>&1 &
SIM_PID=$!
PIDS+=("${SIM_PID}")
rosrun pplanner pplanner > "${OUT_DIR}/pplanner.log" 2>&1 &
PLANNER_PID=$!
PIDS+=("${PLANNER_PID}")

echo "[demo] waiting for the planner services"
for _ in $(seq 1 60); do
  rosservice list 2>/dev/null | grep -q "^/start_to_explore$" && break
  sleep 1
done
# let the planner build its local graph and frontiers from a few map updates
sleep 10
echo "[demo] calling /start_to_explore"
timeout 30 rosservice call /start_to_explore "{}"

echo "[demo] exploring for ${DURATION} s"
ELAPSED=0
while [ "${ELAPSED}" -lt "${DURATION}" ]; do
  sleep 10
  ELAPSED=$((ELAPSED + 10))
  if ! kill -0 "${PLANNER_PID}" 2>/dev/null; then
    echo "[demo] pplanner exited early"
    break
  fi
  grep "\[toy_sim\] pose" "${OUT_DIR}/toy_sim.log" | tail -n 1 | sed 's/^.*\[toy_sim\]/[demo] t='"${ELAPSED}"'s/'
done

PLANNER_ALIVE=1
kill -0 "${PLANNER_PID}" 2>/dev/null || PLANNER_ALIVE=0
kill -INT "${SIM_PID}" 2>/dev/null
for _ in $(seq 1 10); do [ -f "${OUT_DIR}/summary.txt" ] && break; sleep 1; done

PLOG="${OUT_DIR}/pplanner.log"
echo "[demo] planner events: targets selected=$(grep -c 'global target id is set' "${PLOG}")," \
  "paths reached=$(grep -c 'Reached end of path' "${PLOG}")," \
  "dijkstra failures=$(grep -c 'Could not find the shortest path' "${PLOG}")," \
  "errors=$(grep -c 'ERROR' "${PLOG}")"
grep "global target id is set" "${PLOG}" | tail -n 3 | sed 's/^.*\]: /[demo]   pplanner: /; s/\x1b\[[0-9;]*m//g'

if [ ! -f "${OUT_DIR}/summary.txt" ]; then
  echo "[demo] no simulator summary"
  echo "[demo] RESULT: FAIL"
  exit 1
fi
echo "[demo] summary:"
sed 's/^/[demo]   /' "${OUT_DIR}/summary.txt"
python3 - "${OUT_DIR}/summary.txt" "${MIN_AREA}" "${PLANNER_ALIVE}" <<'PYEOF'
import sys

summary = dict(line.strip().split("=", 1) for line in open(sys.argv[1], encoding="utf-8") if "=" in line)
min_area = float(sys.argv[2])
planner_alive = sys.argv[3] == "1"
initial_area = 36.0  # the first 6 m x 6 m local map
new_area = float(summary["explored_area"]) - initial_area
collisions = int(summary["collisions"])
print("[demo] newly explored area: %.2f m^2 (threshold %.0f), distance %s m, collisions %d, "
      "planner alive %s" % (new_area, min_area, summary["distance"], collisions, planner_alive))
ok = new_area >= min_area and collisions == 0 and planner_alive
print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
sys.exit(0 if ok else 1)
PYEOF
