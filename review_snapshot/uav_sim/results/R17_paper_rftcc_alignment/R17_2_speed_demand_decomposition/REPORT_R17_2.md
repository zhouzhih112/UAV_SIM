# R17.2 speed-demand decomposition

This is one nominal 30 s provenance run. No control law, gain, rate, clamp, graph, PX4 parameter, Excel workbook, DoS/Fault/LSTM path, or Eq34 parameter was changed.

## Reconstruction gate

- Source CSV: `/home/lu/uav_sim_results/r17_2_speed_demand_decomposition_p80_seed13_30s_retry/timing/r17_2_speed_demand_decomposition.csv`
- Raw rows: 5895; unique UAV/tick rows used: 5509.
- `max(reconstruction_error_norm)` = 5.34754222183e-15; `P99` = 3.55964580964e-15; threshold = 1e-5.
- **PASS_DECOMPOSITION_VALIDITY**.
- The reconstruction includes the controller's internal base horizontal clamp, derivative-stage clamp, final along/cross clamp, altitude-integral z term, and optional slew output.

## 20–30 s fleet pooled contribution

| term | mean ΔV | RMS ΔV | P95 | negative fraction |
|:--|--:|--:|--:|--:|
| tracking | -1.563435 | 1.567277 | 1.701224 | 1.000 |
| formation | 0.000168 | 0.004126 | 0.007881 | 0.491 |
| velocity | -0.013836 | 0.216117 | 0.409881 | 0.615 |
| derivative | 0.001783 | 0.002586 | 0.005278 | 0.145 |
| along | -1.992588 | 1.997466 | 2.167739 | 1.000 |
| cross | 0.001558 | 0.001560 | 0.001711 | 0.000 |
| clamp | 1.292583 | 1.396537 | 1.789768 | 0.004 |

## Classification

**C. Tracking + along-track duplicate correction dominates**

- Tracking-term-along vs along-term correlation: `1.000000`.
- Tracking-error-along vs along-error correlation: `1.000000`.
- Tracking + along negative contribution share: `0.996`.
- In the same 20–30 s window, `V_before_clamp` mean = `12.7133 m/s`, min = `12.1093 m/s`, and it is below the 14 m/s floor for `0.958` of samples.
- Therefore the 14 m/s clamp is a downstream safety symptom whenever `V_before_clamp < 14`, not the upstream root cause.
- `cross_term_along` is included in the raw provenance CSV and is expected to be near zero; the exact term projection is in the correlation/CSV outputs.

## Interpretation

The first stage at which the command-speed magnitude falls is identified by the signed ΔV rows and the waterfall plot. `Vactual` is the horizontal MAVROS ground-speed norm; it is not an airspeed measurement. If it stays closer to Excel Vref than to Vd, that describes plant inertia/low-level behavior after the demand has already been altered; it does not justify tuning PX4 before resolving the dominant outer-loop correction.

Eq34 remains `BLOCKED_EQ34_MODEL_PARAMETERS`. Stop here for user review; do not automatically disable a correction or run the 90 s/complex scenario.

## Outputs

- `speed_demand_stage_waterfall_0_30.png`
- `speed_delta_by_term_20_30.png`
- `along_track_duplicate_correction.png`
- `speed_clamp_entry_provenance.png`
- `r17_2_stage_summary.csv`
- `r17_2_term_delta_summary.csv`
- `r17_2_speed_demand_contribution_rank.csv`
- `r17_2_duplicate_correction_correlation.csv`
- `r17_2_clamp_provenance.csv`
