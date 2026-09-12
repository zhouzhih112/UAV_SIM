# R17.1 speed command provenance audit

Run: `r17_1_speed_provenance_p80_seed13_30s`
The audit is post-processing only. No controller parameter, Excel workbook, PX4 setting, rate, filter, graph, DoS, Fault, or LSTM setting was changed.

## Validity

- Source CSV: `/home/lu/uav_sim_results/r17_1_speed_provenance_p80_seed13_30s/timing/r17_1_speed_provenance.csv`
- Raw provenance rows: 5985; unique mission-time snapshots used for metrics/plots: 5932. Duplicate timestamps are retained in the raw log but deduplicated by keeping the last snapshot per UAV/tick.
- Manifest: `/home/lu/uav_sim_results/r17_1_speed_provenance_p80_seed13_30s/manifest.yaml`; formal 50 Hz logging is complete and manifest success is true.
- Source 80 Hz, controller 50 Hz, publisher 50 Hz, latest-valid-snapshot, PAPER_GRAPH_ONLY, legacy output, seed 13, nominal 30 s. DoS/Fault/LSTM are OFF.
- `V_actual_ground` is the horizontal MAVROS velocity norm (ground-speed-like): `hypot(v_local.x, v_local.y)`. `V_air` is unavailable (`V_air_valid=0`), so this is not an airspeed claim.

## Required chain

`Vref Excel → Vd_raw → Vd_limited → Vactual_ground → thrust_raw → thrust_limited/applied`. The provenance CSV contains each stage and the clamp/limit flags.

## Classification (8–30 s)

- Primary classification: **A — formation/trajectory demand divergence (primary)**.
- Pooled `RMSE(Vd_limited−Vref)` = 2.2228 m/s; pooled `RMSE(Vactual−Vd_limited)` = 2.3088 m/s; pooled `RMSE(Vactual−Vref)` = 0.2669 m/s; pooled command correction RMSE = 2.2228 m/s.
- The actual ground-speed signal stays substantially closer to the Excel reference than to the limited command. This is evidence that the graph/position layer is changing the demand; it is not evidence that the aircraft is following the commanded speed. The command-tracking discrepancy is reported separately rather than hidden.
- No airspeed-based conclusion is possible. Along-track correction was not logged in this R17.1 schema, so an along-track correlation is explicitly unavailable; the paper graph/tracking correlations are reported below.

## Vd clipping audit

The controller's logged speed bounds are `minimum_speed=14.0 m/s` and `maximum_speed=27.0 m/s`. In the formal 8–30 s interval, `Vd_raw` never reaches 14 m/s, while `Vd_limited` is exactly at the 14 m/s lower bound for approximately 58.8–59.7% of samples (UAV1–UAV4); the upper bound is never active. Therefore the repeated 14 m/s value is **minimum-speed saturation**, not a natural unconstrained result. Exact per-UAV/window values are in `r17_1_speed_rmse.csv`.

## R_inner

`R_inner = RMSE(Vactual_ground−Vd_limited) / RMSE(Vactual_ground−Vref)`. Values much larger than one mean the actual ground-speed trace is closer to Vref than to Vd; they do not prove a low-level actuator fault.

| UAV | window | RMSE ref | RMSE command | R_inner | correction RMSE | speed clamp | thrust limit |
|---:|:---:|---:|---:|---:|---:|---:|---:|
| 1 | 0_8 | 0.9572 | 1.4646 | 1.530 | 1.3346 | 0.561 | 0.000 |
| 1 | 8_30 | 0.2684 | 2.3074 | 8.598 | 2.2222 | 0.597 | 0.000 |
| 1 | 20_30 | 0.3236 | 2.2925 | 7.085 | 2.2885 | 0.956 | 0.000 |
| 2 | 0_8 | 0.9570 | 1.4634 | 1.529 | 1.3112 | 0.551 | 0.000 |
| 2 | 8_30 | 0.2661 | 2.3083 | 8.675 | 2.2219 | 0.593 | 0.000 |
| 2 | 20_30 | 0.3226 | 2.2946 | 7.113 | 2.2875 | 0.952 | 0.000 |
| 3 | 0_8 | 0.9332 | 1.4366 | 1.540 | 1.2820 | 0.545 | 0.000 |
| 3 | 8_30 | 0.2682 | 2.3130 | 8.625 | 2.2218 | 0.589 | 0.000 |
| 3 | 20_30 | 0.3241 | 2.2913 | 7.070 | 2.2859 | 0.947 | 0.000 |
| 4 | 0_8 | 0.9564 | 1.4642 | 1.531 | 1.3379 | 0.561 | 0.000 |
| 4 | 8_30 | 0.2651 | 2.3062 | 8.700 | 2.2255 | 0.594 | 0.000 |
| 4 | 20_30 | 0.3211 | 2.2880 | 7.125 | 2.2877 | 0.949 | 0.000 |

## Interpretation and gate

- Case A is the primary diagnosis when the Vd–Vref divergence is large while Vactual remains closer to Vref. The large `Vactual−Vd` term is retained as a second, low-level/interface discrepancy; because Vd itself is already displaced, this run is not sufficient to call it a pure Case B failure.
- Clamp fractions and thrust-limit fractions are in `r17_1_clamp_summary.csv` and `r17_1_thrust_summary.csv`; no thrust rate limiter was enabled.
- **Eq34 gate remains BLOCKED.** This run is nominal provenance diagnosis only. No DoS/Fault/LSTM reopening is authorized by this report.

## Files

- `speed_command_provenance_0_30.png`
- `speed_error_decomposition_0_30.png`
- `speed_command_vs_tracking_graph_error.png`
- `speed_thrust_chain_0_30.png`
- `r17_1_speed_rmse.csv`, `r17_1_command_correction.csv`, `r17_1_thrust_summary.csv`, `r17_1_clamp_summary.csv`, `r17_1_correlation_summary.csv`
