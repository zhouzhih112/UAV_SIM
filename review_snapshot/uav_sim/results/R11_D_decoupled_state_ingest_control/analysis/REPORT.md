# R11-D decoupled state-ingest/control-consumption audit

- Source fixed at R11-C validated ~125 Hz MAVROS/PX4 LOCAL_POSITION_NED.
- Controller nominal rate remains 50 Hz.
- Fixed arm changes only `r11d_state_consumption_mode` to `LATEST_VALID_SNAPSHOT`.
- Freshness uses existing `state_alignment_max_age`; group source skew uses the same validated window. No filter, prediction, gain, PX4, Excel, topology, DoS, Fault, or LSTM change.

## Baseline_M vs Fixed_M

- Fixed effective controller rates [Hz]: 49.5877, 49.5877, 49.5877, 49.5877
- Fixed hold fraction: 0.0042
- consumed age delta mean/P95/P99 [ms]: 3.5900 / 4.0000 / 4.0000
- source skew delta P95/P99 [ms]: 4.0000 / 0.0000
- raw / relative / formation 24–26 Hz reduction: 20.35% / 36.75% / -159.50%
- alternating |rho| fixed: 0.00544
- formation RMSE ratios: 1.1908, 2.3271, 0.8410, 0.6214
- fleet formation RMSE ratio: 1.1453; max-error ratio: 2.2375
- 0–5 Hz energy ratios: 1.0226, 0.9329, 0.9031
- worst heading/bank/speed tracking ratios: 0.9669 / 0.9664 / 0.9895
- pair gate: **FAIL**

## Baseline_N vs Fixed_N

- Fixed effective controller rates [Hz]: 49.6902, 49.6902, 49.6902, 49.6902
- Fixed hold fraction: 0.0034
- consumed age delta mean/P95/P99 [ms]: 4.9654 / 4.0000 / 4.0000
- source skew delta P95/P99 [ms]: 4.0000 / 0.0000
- raw / relative / formation 24–26 Hz reduction: 17.97% / 46.77% / -75.69%
- alternating |rho| fixed: 0.01967
- formation RMSE ratios: 1.8126, 1.2320, 2.4011, 1.2563
- fleet formation RMSE ratio: 1.7520; max-error ratio: 7.2652
- 0–5 Hz energy ratios: 1.0580, 1.2513, 4.6741
- worst heading/bank/speed tracking ratios: 0.9734 / 1.0089 / 0.9837
- pair gate: **FAIL**

## Final gate

**FAIL — one or more R11-D gates were not satisfied**
