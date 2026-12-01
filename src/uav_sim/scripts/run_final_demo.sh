#!/usr/bin/env bash
set -euo pipefail

WS="/home/lu/catkin_ws/src/uav_sim"
RESULT_ROOT="/home/lu/uav_sim_results/final_full_demo_20260911"
EXCEL="${WS}/data/UAV_dataset_4uav_ros_vtol_combined.xlsx"
EXPECTED_SHA="7d350df532c4a97ef4226c39e5d6ba3578d423c50509b091e353e50822ef5c47"

source /opt/ros/noetic/setup.bash
if [ -f /home/lu/catkin_ws/devel/setup.bash ]; then
  source /home/lu/catkin_ws/devel/setup.bash
fi

mkdir -p "${RESULT_ROOT}/snapshots" "${RESULT_ROOT}/analysis"
ACTUAL_SHA="$(sha256sum "${EXCEL}" | awk '{print $1}')"
if [ "${ACTUAL_SHA}" != "${EXPECTED_SHA}" ]; then
  echo "Excel SHA256 mismatch: ${ACTUAL_SHA}" >&2
  exit 2
fi

GIT_COMMIT="$(git -C /home/lu/catkin_ws rev-parse HEAD 2>/dev/null || echo unavailable)"
printf 'git_commit: %s\nexcel_sha256: %s\n' "${GIT_COMMIT}" "${ACTUAL_SHA}" > "${RESULT_ROOT}/snapshots/run_metadata.txt"
cp "${WS}/config/paper_scenarios.yaml" "${RESULT_ROOT}/snapshots/paper_scenarios.yaml"
cp "${WS}/launch/paper_experiment.launch" "${RESULT_ROOT}/snapshots/paper_experiment.launch"
cp "${WS}/scripts/resilient_trajectory_controller.py" "${RESULT_ROOT}/snapshots/resilient_trajectory_controller.py"

run_one() {
  local run_id="$1"
  local scenario="$2"
  local compensation="$3"
  local run_dir="${RESULT_ROOT}/${run_id}"
  if [ -e "${run_dir}/manifest.yaml" ]; then
    echo "Refusing to overwrite completed run: ${run_dir}" >&2
    exit 3
  fi
  roslaunch uav_sim paper_experiment.launch \
    scenario:="${scenario}" controller_mode:=2 gazebo_gui:=false \
    record_bag:=false archive_workbook:=false run_duration:=90.0 \
    results_root:="${RESULT_ROOT}" run_id:="${run_id}" \
    detector_mode:=off fault_compensation_mode:="${compensation}" \
    dt_speed_test_mode:=OFF speed_actuation_mode:=legacy_linear \
    graceful_degradation_uav_id:=0
  RUN_DIR="${run_dir}" python3 - <<'PY'
import os, sys, yaml
run_dir = os.environ["RUN_DIR"]
with open(os.path.join(run_dir, "manifest.yaml"), encoding="utf-8") as stream:
    manifest = yaml.safe_load(stream)
if not manifest.get("success") or manifest.get("approach_abort"):
    raise SystemExit("run integrity gate failed: " + run_dir)
samples = manifest.get("formal_logging", {}).get("formal_written_samples", [])
if samples and any(int(value) != 4500 for value in samples):
    raise SystemExit("formal sample gate failed: " + run_dir)
PY
}

run_one 01_nominal nominal off
run_one 02_fault_no_comp actuator_fault_source_exact off
run_one 03_fault_bounded_ftc actuator_fault_source_exact known

PYTHONPATH="${WS}/scripts" python3 "${WS}/scripts/analyze_final_demo.py" \
  --nominal "${RESULT_ROOT}/01_nominal" \
  --fault-no-comp "${RESULT_ROOT}/02_fault_no_comp" \
  --fault-ftc "${RESULT_ROOT}/03_fault_bounded_ftc" \
  --out-dir "${RESULT_ROOT}/analysis"

echo "Final demonstration results: ${RESULT_ROOT}"
