# R11-B MAVROS Nyquist artifact A/B audit

- Window: 8.000 to 90.000 s
- PX4 estimator, controller gains, physics, Excel and scenario flags were not changed.
- Option A high-rate PX4 ROS source: unavailable in this runtime; evaluated Option B timestamp-aware resampling.

## Timing and validity

```csv
run,valid,controller_rate_hz_min,raw_age_p95_ms,raw_age_p99_ms,consumed_age_p95_ms,consumed_age_p99_ms,source_skew_p95_ms
Baseline_I,True,49.602303225491625,20.000000000010232,31.999999999982265,20.000000000010232,31.999999999982265,16.000000000019554
Fixed_I,True,49.79258174719374,20.000000000010232,24.00000000000091,29.000000000024784,33.00000000000125,20.000000000010232
Baseline_J,True,49.91704889235875,20.000000000010232,39.99999999999204,20.000000000010232,39.99999999999204,24.00000000000091
Fixed_J,True,49.812121803630674,20.000000000010232,36.000000000001364,28.999999999996362,36.000000000001364,19.99999999998181
```

## Pair decisions

- Baseline_I_vs_Fixed_I: controller-consumed ratio 0.2137 (>=80% reduction), relative-position ratio 0.3164 (>=70% reduction) — FAIL
- Baseline_J_vs_Fixed_J: controller-consumed ratio 0.3486 (>=80% reduction), relative-position ratio 0.2221 (>=70% reduction) — FAIL
- Controller effective-rate gate: PASS
- Alternating residual correlation gate (|rho| < 0.2): PASS; max |rho|=0.0002676
- Formation RMSE no-regression gate (<= +5%): FAIL
- Baseline_I vs Fixed_I UAV1 formation RMSE ratio 1.4211 — FAIL
- Baseline_I vs Fixed_I UAV2 formation RMSE ratio 1.5586 — FAIL
- Baseline_I vs Fixed_I UAV3 formation RMSE ratio 1.1449 — FAIL
- Baseline_I vs Fixed_I UAV4 formation RMSE ratio 0.6485 — PASS
- Baseline_J vs Fixed_J UAV1 formation RMSE ratio 1.6600 — FAIL
- Baseline_J vs Fixed_J UAV2 formation RMSE ratio 1.0674 — FAIL
- Baseline_J vs Fixed_J UAV3 formation RMSE ratio 1.2508 — FAIL
- Baseline_J vs Fixed_J UAV4 formation RMSE ratio 1.6575 — FAIL

## Final classification

**E — acceptance not demonstrated; no further tuning performed**
