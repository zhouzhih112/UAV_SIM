# UAV formation-oscillation review snapshot

This is a minimal, read-only review snapshot of the current ROS1 Noetic + PX4
SITL + Gazebo Classic four-VTOL simulation. It was prepared for external code
review after the R7 nominal clean-start run.

## Review question

The state chain is now close to the requested timing target, but the formation
error still contains a repeatable oscillatory bump (approximately around
experiment time 35 s) and high-frequency residual jitter. Please inspect the
formation-error computation and the position/velocity-to-attitude command path
before changing any gains.

Frozen items for this review:

- `data/UAV_dataset_4uav_ros_vtol_combined.xlsx` is unchanged (SHA256:
  `7d350df532c4a97ef4226c39e5d6ba3578d423c50509b091e353e50822ef5c47`).
- Fixed-time nonlinear functions, gains, physics frequency, controller rate,
  DoS/Fault/LSTM schedules, and reference generation were not changed for the
  R7 audit.
- No real boards or remote hosts were used.

## R7 evidence

The completed run has `manifest success=true`, `approach_abort=false`, and
4500/4500 formal samples for each UAV. In the formal 8--90 s window:

- MAVROS odometry source and independent receive callback: approximately 50 Hz
  for every UAV.
- Unique atomic snapshots: UAV1 49.80 Hz, UAV2 49.44 Hz, UAV3 49.46 Hz,
  UAV4 49.68 Hz.
- Complete four-UAV atomic control update: 49.427 Hz (4053/4097 timer groups).
- Formation-error RMSE: UAV1 0.096 m, UAV2 0.101 m, UAV3 0.103 m, UAV4 0.082 m.

The raw F1 MAVLink topic was not exposed by MAVROS, so raw
`LOCAL_POSITION_NED` transport frames are marked unavailable rather than
treated as zero-rate.

## Relevant files

- `uav_sim/scripts/resilient_trajectory_controller.py`: state snapshot gate,
  formation metric, and attitude/thrust command path.
- `uav_sim/src/uav_sim/resilient_control.py`: control primitives.
- `uav_sim/src/uav_sim/trajectory.py`: reference/derivative utilities.
- `uav_sim/src/uav_sim_hil/`: DT/fault/formation helper modules imported by the
  controller.
- `uav_sim/launch/` and `uav_sim/config/`: nominal launch and scenario wiring.
- `uav_sim/data/`: frozen Excel reference and original generator reference.

## Result artifacts

- `results/V6_STATE_CHAIN_DIAGNOSTIC_R7_20260912/analysis/REPORT.md`
- `results/V6_STATE_CHAIN_DIAGNOSTIC_R7_20260912/analysis/state_chain_metrics.json`
- `results/V6_STATE_CHAIN_DIAGNOSTIC_R7_20260912/analysis/formation_error_r7.png`

The image uses `formation_error_reference` from the four `uavN_actual.csv`
logs; the shaded first eight seconds are excluded from the formal RMSE.
