# R11-A raw Odom high-frequency root-cause REPORT

Window: 8.0 - 88.0 s mission time (formal evaluation).

Runs analyzed: 2 nominal raw-state-chain recordings.


## Layer summary (median 22-27 Hz amplitude, m)

| layer | median 22-27 Hz amp (m) |
|---|---|
| gazebo | 0.00018 |
| mavros | 0.00340 |
| controller_raw | 0.00340 |
| controller_aligned | 0.00216 |
| residual mavros-gazebo | 0.00374 |
| residual controller-mavros | 0.00000 |

## Final classification

**B. PX4 state estimator**

- primary: first-layer 25 Hz (22-27 Hz) amplitudes: gazebo=0.00018, mavros=0.00340, controller_raw=0.00340, aligned=0.00216; residual mavros-gazebo=0.00374, controller-mavros=0.00000; odom<->formation 25 Hz coherence=0.03, gazebo<->mavros coherence=0.01
- cause: Gazebo is smooth but the mavros-gazebo residual carries the 25 Hz (residual amp 0.00374 vs MAVROS amp 0.00340); the component is introduced in the PX4 estimator/MAVROS bridge

## Answers

- First layer containing a stable ~25 Hz component: PX4/MAVROS (estimator/bridge)
- Real motion vs measurement/bridge artifact: measurement/bridge artifact (upstream of the controller)
- Strongest UAV/axis: see per_uav_axis_spectrum.csv
- self-neighbor phase amplification: see per_edge_relative_spectrum.csv
- raw Odom <-> formation error 25 Hz coherence: see coherence_summary.csv
- Fix required: to be decided only after R11-A root cause is confirmed (no fix applied this round)

## One-liner (handoff section 32)

约25Hz编队误差的上游源首次出现在 PX4 estimator/MAVROS bridge 层，经 self-neighbor 相对位置计算 被 放大/引入，因此根因归类为 B. PX4 state estimator

