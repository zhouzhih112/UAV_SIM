# R11-C source-side MAVROS fix A/B audit

- Fix: request PX4 LOCAL_POSITION_NED at the native 125 Hz uORB cadence; controller remains latest-fresh atomic 50 Hz.
- Modified stage: PX4 -> MAVLink LOCAL_POSITION_NED -> MAVROS local_position/odom source cadence.
- No controller gains, PX4 EKF/PID, Excel, topology, scenario, alignment gate, filter, or predictor changed.

## Baseline_K vs Fixed_K

- consumed age mean/P95/P99 delta: -0.254 / 16.000 / 20.000 ms
- controller min rate: 28.6373 Hz; hold degradation: 35.014 pp
- raw / relative / formation 24-26 Hz reduction: 66.20% / 47.97% / 98.16%
- alternating |rho|: baseline 0.97493 -> fixed 0.01080
- measured MAVROS source rate min: 50.000 -> 124.146 Hz
- per-UAV formation RMSE ratios: 0.7979, 0.6443, 0.5087, 0.8175
- fleet mean RMSE ratio: 0.6816; max-error ratio: 0.5849
- 0-5 Hz position/relative/formation energy ratios: 1.2356, 1.2337, 1.0567
- heading/bank/speed worst per-UAV RMSE ratios: 0.9990, 1.0034, 0.9971
- pair gate: **FAIL**

## Baseline_L vs Fixed_L

- consumed age mean/P95/P99 delta: -0.926 / 16.000 / 20.000 ms
- controller min rate: 27.3020 Hz; hold degradation: 35.401 pp
- raw / relative / formation 24-26 Hz reduction: 58.33% / 62.38% / 98.23%
- alternating |rho|: baseline 0.98340 -> fixed 0.00981
- measured MAVROS source rate min: 49.998 -> 124.256 Hz
- per-UAV formation RMSE ratios: 0.2894, 0.3407, 0.9207, 0.1870
- fleet mean RMSE ratio: 0.3476; max-error ratio: 0.6514
- 0-5 Hz position/relative/formation energy ratios: 0.9986, 2.2538, 0.3499
- heading/bank/speed worst per-UAV RMSE ratios: 1.0002, 1.0569, 0.9984
- pair gate: **FAIL**

## Final gate

**FAIL — source-side fix not demonstrated**
