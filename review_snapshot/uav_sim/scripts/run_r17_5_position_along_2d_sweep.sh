#!/usr/bin/env bash
set -u
set -o pipefail

ROOT="${UAV_SIM_RESULTS_ROOT:-/home/lu/uav_sim_results}"
PACKAGE_ROOT="${UAV_SIM_PACKAGE_ROOT:-/tmp/uav_window_review/review_snapshot/uav_sim}"
CATKIN_WS="${UAV_SIM_CATKIN_WS:-/tmp/r17_catkin_ws}"
RUN_TIMEOUT_S="${R17_5_RUN_TIMEOUT_S:-180}"
SWEEP_DIR="${ROOT}/r17_5_position_along_2d_gain_sweep"
mkdir -p "${SWEEP_DIR}"
POSITION_VALUES=(0.10 0.12 0.14 0.16 0.18 0.20 0.22)
ALONG_VALUES=(0.06 0.08 0.10 0.12 0.14 0.16 0.18)

log() { printf '[R17.5] %s\n' "$*"; }

cleanup_known_processes() {
  if [[ -s "${SWEEP_DIR}/active_pgid" ]]; then
    local pgid
    pgid="$(sed -n '1p' "${SWEEP_DIR}/active_pgid" 2>/dev/null || true)"
    if [[ "${pgid}" =~ ^[0-9]+$ ]]; then
      kill -TERM -- "-${pgid}" 2>/dev/null || true
      sleep 2
      kill -KILL -- "-${pgid}" 2>/dev/null || true
    fi
  fi
  python3 - <<'PY'
import os, signal, subprocess
patterns = ('paper_experiment.launch', 'resilient_trajectory_controller.py',
            'vtol_takeoff_controller.py', 'spawn_px4_vtol_sitl.py',
            'dos_link_emulator.py', 'gzserver', 'gzclient')
try:
    lines = subprocess.check_output(['ps', '-eo', 'pid=,args='], text=True).splitlines()
except Exception:
    lines = []
self_pid = os.getpid()
for line in lines:
    parts = line.strip().split(None, 1)
    if not parts:
        continue
    try:
        pid = int(parts[0])
    except ValueError:
        continue
    if pid == self_pid:
        continue
    args = parts[1] if len(parts) > 1 else ''
    if any(pattern in args for pattern in patterns):
        try:
            os.kill(pid, signal.SIGTERM)
        except (ProcessLookupError, PermissionError, ValueError):
            pass
PY
  sleep 2
}

tag_value() { python3 - "$1" <<'PY'
import sys
print('%03d' % round(float(sys.argv[1]) * 100))
PY
}

manifest_matches() {
  python3 - "$1" "$2" "$3" <<'PY'
import sys, yaml
try:
    with open(sys.argv[1], encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    ok = (data.get('status') == 'completed'
          and abs(float(data.get('position_gain')) - float(sys.argv[2])) < 1e-9
          and abs(float(data.get('along_track_position_boost')) - float(sys.argv[3])) < 1e-9)
except Exception:
    ok = False
raise SystemExit(0 if ok else 1)
PY
}

write_provenance() {
  local run_dir="$1" position="$2" along="$3" keff="$4"
  {
    printf 'R17.5 runtime provenance\n'
    printf 'run_dir: %s\npackage_root: %s\ncatkin_ws: %s\n' "${run_dir}" "${PACKAGE_ROOT}" "${CATKIN_WS}"
    printf 'source_rate_hz: 80\ncontroller_rate_hz: 50\npublisher_rate_hz: 50\nseed: 13\nduration_s: 30\nscenario: nominal\n'
    printf 'paper_rftcc_mode: PAPER_GRAPH_ONLY\nDoS: OFF\nFault: OFF\nLSTM: OFF\nR12: OFF\nR13_override: OFF\nR14_override: OFF\nR15: OFF\nR16: OFF\nEq34: BLOCKED\n'
    printf 'position_gain_override: %s\nalong_track_position_boost_override: %s\nK_eff: %s\n' "${position}" "${along}" "${keff}"
    printf '\n-- git rev-parse HEAD --\n'
    git -C "${PACKAGE_ROOT}/.." rev-parse HEAD 2>&1 || true
    printf '\n-- launch command --\n'
    printf '%q ' roslaunch "${PACKAGE_ROOT}/launch/paper_experiment.launch" "position_gain:=${position}" "along_track_position_boost:=${along}"
    printf '\n'
  } > "${run_dir}/runtime_provenance.txt"
}

run_one() {
  local position="$1" along="$2" keff="$3"
  local ptag atag run_id run_dir log_path launch_pid elapsed rc
  ptag="$(tag_value "${position}")"; atag="$(tag_value "${along}")"
  run_id="r17_5_p${ptag}_a${atag}_p80_seed13_30s"
  run_dir="${ROOT}/${run_id}"; log_path="${run_dir}/batch_roslaunch.log"
  mkdir -p "${run_dir}"
  if [[ -f "${run_dir}/manifest.yaml" ]] && manifest_matches "${run_dir}/manifest.yaml" "${position}" "${along}"; then
    log "P=${position} A=${along}: existing completed run reused"
    printf '%s,%s,%s,%s,%s,%s\n' "${position}" "${along}" "${keff}" "${run_id}" REUSED "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
    return 0
  fi
  cleanup_known_processes
  write_provenance "${run_dir}" "${position}" "${along}" "${keff}"
  printf '%s,%s,%s,%s,%s,%s\n' "${position}" "${along}" "${keff}" "${run_id}" RUNNING "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  log "P=${position} A=${along} K=${keff}: starting ${run_id} (timeout ${RUN_TIMEOUT_S}s)"
  source /opt/ros/noetic/setup.bash
  source /home/lu/catkin_ws/devel/setup.bash
  source "${CATKIN_WS}/devel/setup.bash"
  export PYTHONPATH="${PACKAGE_ROOT}/src:${PYTHONPATH:-}"
  setsid roslaunch "${PACKAGE_ROOT}/launch/paper_experiment.launch" \
    scenario_config:="${PACKAGE_ROOT}/config/paper_scenarios.yaml" excel_path:="${PACKAGE_ROOT}/data/UAV_dataset_4uav_ros_vtol_combined.xlsx" \
    world_name:="${PACKAGE_ROOT}/worlds/village_recon.sdf" scenario:=nominal controller_mode:=2 paper_rftcc_mode:=PAPER_GRAPH_ONLY \
    r17_1_speed_provenance_enabled:=false r17_2_speed_demand_decomposition_enabled:=true \
    position_gain:="${position}" along_track_position_boost:="${along}" seed:=13 run_id:="${run_id}" results_root:="${ROOT}" run_duration:=30 \
    record_bag:=false gazebo_gui:=false update_rate:=50 r11_diagnostics_enabled:=false r11e_ingress_enabled:=false \
    r11c_state_source_mode:=SOURCE_SIDE_FIXED r11c_source_feedback_rate:=80 r11d_state_consumption_mode:=LATEST_VALID_SNAPSHOT \
    r12_event_driven_coherent_control:=false r13_control_chain_diagnostics_enabled:=true r14_velocity_command_diagnostics_enabled:=false \
    r15_command_slew_diagnostics_enabled:=false velocity_command_slew_limit:=0 r16_formation_deadband_diagnostics_enabled:=false \
    formation_deadband_enabled:=false fault_compensation_mode:=off detector_mode:=off attitude_id_excitation_enabled:=false \
    >"${log_path}" 2>&1 &
  launch_pid=$!
  printf '%s\n' "$(ps -o pgid= -p "${launch_pid}" | tr -d ' ')" > "${SWEEP_DIR}/active_pgid"
  elapsed=0; rc=0
  while kill -0 "${launch_pid}" 2>/dev/null; do
    if (( elapsed >= RUN_TIMEOUT_S )); then
      log "P=${position} A=${along}: RUN_TIMEOUT"
      kill -TERM -- "-${launch_pid}" 2>/dev/null || kill -TERM "${launch_pid}" 2>/dev/null || true
      sleep 5
      kill -KILL -- "-${launch_pid}" 2>/dev/null || kill -KILL "${launch_pid}" 2>/dev/null || true
      rc=124; break
    fi
    sleep 1; elapsed=$((elapsed + 1))
  done
  if (( rc == 0 )); then wait "${launch_pid}" || rc=$?; fi
  cleanup_known_processes
  if (( rc == 0 )) && manifest_matches "${run_dir}/manifest.yaml" "${position}" "${along}"; then
    log "P=${position} A=${along}: completed"
    printf '%s,%s,%s,%s,%s,%s\n' "${position}" "${along}" "${keff}" "${run_id}" PASS "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  elif (( rc == 124 )); then
    printf '%s,%s,%s,%s,%s,%s\n' "${position}" "${along}" "${keff}" "${run_id}" RUN_TIMEOUT "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  else
    log "P=${position} A=${along}: FAIL (exit ${rc})"
    printf '%s,%s,%s,%s,%s,%s\n' "${position}" "${along}" "${keff}" "${run_id}" FAIL "${run_dir}" >> "${SWEEP_DIR}/batch_status.csv"
  fi
}

printf 'position_gain,along_gain,K_eff,run_id,status,run_dir\n' > "${SWEEP_DIR}/batch_status.csv"
for position in "${POSITION_VALUES[@]}"; do
  for along in "${ALONG_VALUES[@]}"; do
    keff="$(python3 - "${position}" "${along}" <<'PY'
import sys
print('%.2f' % (float(sys.argv[1]) + float(sys.argv[2])))
PY
)"
    valid="$(python3 - "${keff}" <<'PY'
import sys
print('1' if 0.24 <= float(sys.argv[1]) <= 0.38 else '0')
PY
)"
    [[ "${valid}" == 1 ]] || continue
    run_one "${position}" "${along}" "${keff}"
  done
done
cleanup_known_processes
rm -f "${SWEEP_DIR}/active_pgid" 2>/dev/null || true
log "batch complete; status=${SWEEP_DIR}/batch_status.csv"

# The analyzer is read-only and runs only after every candidate has reached a
# terminal status.  Its output lives in the checked-out review snapshot.
ANALYSIS_OUTPUT="${PACKAGE_ROOT}/results/R17_paper_rftcc_alignment/R17_5_position_along_2d_gain_sweep"
PYTHONPATH="${PACKAGE_ROOT}/scripts:${PYTHONPATH:-}" python3 \
  "${PACKAGE_ROOT}/scripts/analyze_r17_5_position_along_2d_sweep.py" \
  --runs-root "${ROOT}" --output "${ANALYSIS_OUTPUT}" \
  >"${SWEEP_DIR}/analyzer.log" 2>&1 || log "analyzer failed; inspect ${SWEEP_DIR}/analyzer.log"
