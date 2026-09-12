# R9-A control-execution-chain diagnostic

R9-A is a nominal, DoS OFF, Fault OFF, LSTM OFF, zero-behavior-change diagnostic run.

## Runtime status

- manifest success: `True`
- approach abort: `False`
- reference timing: **normal: reference skew remains zero**

## Actual execution path

`formation error → cooperative velocity command → atan2 heading → bank feedforward + heading error → bank angle/rate limiter → effective alpha/bank → PX4 roll-sign conversion → AttitudeTarget quaternion + normalized thrust → /plane_N/mavros/setpoint_raw/attitude → PX4 → actual attitude/velocity → formation error`

## Timing summary

- controller dt: `{'count': 16328, 'mean': 20.08231259186673, 'std': 2.732045435370949, 'p95': 24.00000000000091, 'p99': 31.999999999982265, 'max': 63.99999999999295, 'min': 3.9999999999906777, 'gt30ms_count': 204, 'gt40ms_count': 16}`
- setpoint interval: `{'count': 16392, 'mean': 20.00829673011225, 'std': 6.490743454210829, 'p95': 31.999999999982265, 'p99': 36.000000000001364, 'max': 79.99999999998408, 'min': 0.0, 'gt30ms_count': 857, 'gt40ms_count': 71}`
- neighbor age: `{'count': 25788, 'mean': 28.65441290522736, 'std': 8.252970961806938, 'p95': 39.99999999999204, 'p99': 40.000000000020464, 'max': 48.00000000000182, 'min': 7.999999999981355, 'gt30ms_count': 12638, 'gt40ms_count': 645}`
- reference skew: `{'count': 4097, 'mean': 0.0, 'std': 0.0, 'p95': 0.0, 'p99': 0.0, 'max': 0.0, 'min': 0.0, 'gt30ms_count': 0, 'gt40ms_count': 0}`

## 30–40 s causal evidence

Controller dt >30 ms: `40/2000` (2.00%); setpoint interval >30 ms: `91/2000` (4.55%); bank angle limiter active: 0.00%; bank rate limiter active: 1.90%.

The largest 30–40 s formation-error derivatives occur while the raw/limited bank and heading signals remain continuous. The event rows therefore do not establish a limiter-first or setpoint-first causal sequence.

Representative event (UAV1, t≈30.24 s): formation error `0.174457 m` (previous control tick `0.061091 m`), while control-error norm is `0.117772 m`; raw/limited bank are `-1.6649/-1.6649 deg`, controller dt is `20.0 ms`, setpoint interval is `20.0 ms`, and both limiter flags are zero. The first observable jump is therefore in the formation/state-error signal, not in the heading/bank/setpoint chain.

## Heading-wrap and derivative checks

Raw/wrapped heading consistency and derivative-vs-dt statistics are in `r9_control_execution_metrics.yaml`. No raw heading sample exceeded 300 degrees in the formal window.

## Classification

**F — evidence currently insufficient; command and timing chain are not dominant by threshold**

## Required answers

1. Earliest signal: determined from `spike_event_analysis.csv`; see top-10 event rows.
2. Controller lost tick: use controller dt >30 ms counts above.
3. MAVROS setpoint lost tick: use setpoint interval >30 ms counts above.
4. Bank angle limiter: per-UAV activation fractions are in the YAML.
5. Bank rate limiter: per-UAV activation fractions are in the YAML.
6. PX4 roll tracking: per-UAV RMSE/P95/max are in the YAML.
7. Heading wrap: inspect raw/wrapped columns; no controller wrap behavior was changed.
8. Derivative dt amplification: compare derivative-vs-dt plot and CSV.
9. R8 network/reference timing: retained and reported above.
10. Final category: **F — evidence currently insufficient; command and timing chain are not dominant by threshold**. No R9-B/R9-C change was started automatically.
