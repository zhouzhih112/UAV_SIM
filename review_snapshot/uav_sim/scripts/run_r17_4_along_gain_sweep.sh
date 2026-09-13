#!/usr/bin/env bash
set -u

# R17.4 one-factor sweep.  Every candidate is launched with the production
# default controller and one launch override only.  This script deliberately
# does not edit controller/config files or promote any candidate to default.

set -o pipefail

ROOT="${UAV_SIM_RESULTS_ROOT:-/home/lu/uav_sim_results}"
PACKAGE_ROOT="${UAV_SIM_PACKAGE_ROOT:-/tmp/uav_window_review/review_snapshot/uav_sim}"
CATKIN_WS="${UAV_SIM_CATKIN_WS:-/tmp/r17_catkin_ws}"
RUN_TIMEOUT_S="${R17_4_RUN_TIMEOUT_S:-180}"
SWEEP_TAG="r17_4_along_track_gain_sweep"
SWEEP_DIR="${ROOT}/${SWEEP_TAG}"
mkdir -p "${SWEEP_DIR}"

VALUES=(0.24 0.20 0.18 0.16 0.14 0.12 0.10 0.08 0.06 0.04 0.02)

log() { printf '[R17.4] %s\n' "$*"; }

cleanup_known_processes() {
  # First clean the process group owned by the previous candidate, if any.
  if [[ -s "${SWEEP_DIR}/active_pgid" ]]; then
    local pgid
    pgid="$(sed -n '1p' "${SWEEP_DIR}/active_pgid" 2>/dev/null || true)"
    if [[ "${pgid}" =~ ^[0-9]+$ ]]; then
      kill -TERM -- "-${pgid}" 2>/dev/null || true
      sleep 2
      kill -KILL -- "-${pgid}" 2>/dev/null || true
    fi
  fi
  # Remove only known UAV-SITL launch processes left by a failed candidate.
  python3 - <<'PY'
import os, signal, subprocess
patterns = (
    'paper_experiment.launch', 'resilient_trajectory_controller.py',
    'vtol_takeoff_controller.py', 'spawn_px4_vtol_sitl.py',
    'dos_link_emulator.py', 'gzserver', 'gzclient',
)
try:
    lines = subprocess.check_output(['ps', '-eo', 'pid=,args='], text=True).splitlines()
except Exception:
    lines = []
self_pid = os.getpid()
for line in lines:
    parts = line.strip().split(None, 1)
    if not parts or int(parts[0]) == self_pid:
        continue
    pid = int(parts[0])
    args = parts[1] if len(parts) > 1 else ''
    if any(pattern in args for pattern in patterns):
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError, ValueError):
            pass
PY
  sleep 2
}

write_provenance() {
  local run_dir="$1"
  {
    printf 'R17.4 runtime provenance\n'
    printf 'run_dir: %s\n' "${run_dir}"
    printf 'package_root: %s\n' "${PACKAGE_ROOT}"
    printf 'catkin_ws: %s\n' "${CATKIN_WS}"
    printf 'source_rate_hz: 80\ncontroller_rate_hz: 50\npublisher_rate_hz: 50\n'
    printf 'seed: 13\nduration_s: 30\nscenario: nominal\n'
    printf 'paper_rftcc_mode: PAPER_GRAPH_ONLY\n'
    printf 'DoS: OFF\nFault: OFF\nLSTM: OFF\nR12: OFF\nR13_override: OFF\nR14_override: OFF\nR15: OFF\nR16: OFF\nEq34: BLOCKED\n'
    printf 'along_track_position_boost_override: %s\n' "${ALONG_GAIN}"
    printf '\n-- git status --short --branch --\n'
    git -C "${PACKAGE_ROOT}/.." status --short --branch 2>&1 || true
    printf '\n-- git rev-parse HEAD --\n'
    git -C "${PACKAGE_ROOT}/.." rev-parse HEAD 2>&1 || true
    printf '\n-- rospack find uav_sim --\n'
    rospack find uav_sim 2>&1 || true
    printf '\n-- launch command --\n'
    printf '%q ' roslaunch "${PACKAGE_ROOT}/launch/paper_experiment.launch" "along_track_position_boost:=${ALONG_GAIN}"
    printf '\n'
  } > "${run_dir}/runtime_provenance.txt"
}

run_one() {
  local gain="$1"
  local gain_tag="${gain/./}"
  local run_id="r17_4_kalong_${gain_tag}_p80_seed13_30s"
  local run_dir="${ROOT}/${run_id}"
  local log_path="${run_dir}/batch_roslaunch.log"
  mkdir -p "${run_dir}"
  ALONG_GAIN="${gain}"

  if [[ -f "${run_dir}/manifest.yaml" ]] && grep -q '^status: completed' "${run_dir}/manifest.yaml" \
      && grep -q "^along_track_position_boost: ${gain}$" "${run_dir}/manifest.yaml"; then
    log "${gain}: existing completed run reused"
    printf '%s,%s,%s,%s\n' "${gain}" "${run_id}" "REUSED" "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
    return 0
  fi

  cleanup_known_processes
  write_provenance "${run_dir}"
  printf '%s,%s,%s,%s\n' "${gain}" "${run_id}" "RUNNING" "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  log "${gain}: starting ${run_id} (timeout ${RUN_TIMEOUT_S}s)"

  source /opt/ros/noetic/setup.bash
  source /home/lu/catkin_ws/devel/setup.bash
  source "${CATKIN_WS}/devel/setup.bash"
  export PYTHONPATH="${PACKAGE_ROOT}/src:${PYTHONPATH:-}"

  setsid roslaunch "${PACKAGE_ROOT}/launch/paper_experiment.launch" \
    scenario_config:="${PACKAGE_ROOT}/config/paper_scenarios.yaml" \
    excel_path:="${PACKAGE_ROOT}/data/UAV_dataset_4uav_ros_vtol_combined.xlsx" \
    world_name:="${PACKAGE_ROOT}/worlds/village_recon.sdf" \
    scenario:=nominal controller_mode:=2 paper_rftcc_mode:=PAPER_GRAPH_ONLY \
    r17_1_speed_provenance_enabled:=false \
    r17_2_speed_demand_decomposition_enabled:=true \
    along_track_position_boost:="${gain}" \
    seed:=13 run_id:="${run_id}" results_root:="${ROOT}" run_duration:=30 \
    record_bag:=false gazebo_gui:=false update_rate:=50 \
    r11_diagnostics_enabled:=false r11e_ingress_enabled:=false \
    r11c_state_source_mode:=SOURCE_SIDE_FIXED r11c_source_feedback_rate:=80 \
    r11d_state_consumption_mode:=LATEST_VALID_SNAPSHOT \
    r12_event_driven_coherent_control:=false \
    r13_control_chain_diagnostics_enabled:=true \
    r14_velocity_command_diagnostics_enabled:=false \
    r15_command_slew_diagnostics_enabled:=false velocity_command_slew_limit:=0 \
    r16_formation_deadband_diagnostics_enabled:=false formation_deadband_enabled:=false \
    fault_compensation_mode:=off detector_mode:=off attitude_id_excitation_enabled:=false \
    >"${log_path}" 2>&1 &
  local launch_pid=$!
  printf '%s\n' "$(ps -o pgid= -p "${launch_pid}" | tr -d ' ')" > "${SWEEP_DIR}/active_pgid"

  local elapsed=0
  local rc=0
  while kill -0 "${launch_pid}" 2>/dev/null; do
    if (( elapsed >= RUN_TIMEOUT_S )); then
      log "${gain}: RUN_TIMEOUT"
      kill -TERM -- "-${launch_pid}" 2>/dev/null || kill -TERM "${launch_pid}" 2>/dev/null || true
      sleep 5
      kill -KILL -- "-${launch_pid}" 2>/dev/null || kill -KILL "${launch_pid}" 2>/dev/null || true
      rc=124
      break
    fi
    sleep 1
    elapsed=$((elapsed + 1))
  done
  if (( rc == 0 )); then
    wait "${launch_pid}" || rc=$?
  fi
  cleanup_known_processes

  if (( rc == 0 )) && [[ -f "${run_dir}/manifest.yaml" ]] && grep -q '^status: completed' "${run_dir}/manifest.yaml"; then
    log "${gain}: completed"
    printf '%s,%s,%s,%s\n' "${gain}" "${run_id}" "PASS" "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  elif (( rc == 124 )); then
    printf '%s,%s,%s,%s\n' "${gain}" "${run_id}" "RUN_TIMEOUT" "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  else
    log "${gain}: FAIL (exit ${rc})"
    printf '%s,%s,%s,%s\n' "${gain}" "${run_id}" "FAIL" "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  fi
  return 0
}

printf 'along_gain,run_id,status,run_dir\n' > "${SWEEP_DIR}/batch_status.csv"
for value in "${VALUES[@]}"; do
  run_one "${value}"
done
cleanup_known_processes
rm -f "${SWEEP_DIR}/active_pgid" 2>/dev/null || true
log "batch complete; status=${SWEEP_DIR}/batch_status.csv"
