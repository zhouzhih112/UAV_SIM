# R17.3 along-track boost ablation

Only `along_track_position_boost` was overridden from `0.28` to `0.0`; all other controller, graph, rate, clamp, PX4, workbook, and scenario settings remained frozen.

## Validity

- R17.2 run: `/home/lu/uav_sim_results/r17_2_speed_demand_decomposition_p80_seed13_30s_retry`
- R17.3 run: `/home/lu/uav_sim_results/r17_3_along_boost_off_p80_seed13_30s`
- Same seed: 13; same nominal 30 s run and formal windows [8,30), [20,30).
- R17.2 reconstruction gate: max=5.348e-15, P99=3.56e-15, pass=True.
- R17.3 reconstruction gate: max=0, P99=0, pass=True.
- R17.3 `along_term_x/y` are read from the run, not hard-coded; max `along_term_norm` = `0`.
- `r17_3_config_diff.txt` contains exactly the requested one-line parameter replacement.
- R17.3 R13 diagnostics are recording-only; R13 control override remains OFF.

## 20–30 s fleet speed result

| metric | R17.2 | R17.3 | change |
|:--|--:|--:|--:|
| mean V_before_clamp [m/s] | 12.7014 | 14.1160 | +1.4146 |
| minimum-speed clamp fraction | 95.00% | 72.40% | -22.60 pp |
| RMSE(Vd_limited−Vref) [m/s] | 2.2931 | 2.1716 | +5.30% |
| RMSE(Vactual−Vref) [m/s] | 0.3229 | 0.2919 | +9.60% |
| RMSE(Vactual−Vd) [m/s] | 2.2910 | 2.2374 | +2.34% |

## Oscillation / tracking result

- Fleet paper-tracking RMSE ratio R17.3/R17.2: `1.6032`; maximum single-UAV ratio: `1.6055`.
- Formation HF RMS reduction (5–25 Hz, mean UAV1–4): `7.50%`.
- Formation first-difference P99 reduction: `-6.13%`.
- Formation sign-reversal reduction: `-23.87%`.
- Formation 1 s rolling peak-to-peak P95 reduction: `14.75%`.
- Actual-bank HF RMS and desired-heading HF RMS are included in `r17_3_velocity_command_hf_summary.csv`. Frozen R17.2 did not record exact R13 bank-command fields; its comparable actual-bank response is retained, while R17.3 exact `bank_command_raw/limited` is present.

## Classification

**D. Along-track boost removal causes unacceptable tracking degradation**

- speed-demand RMSE reduction: `5.30%`
- R17.3 clamp fraction: `72.40%`
- actual-speed RMSE ratio: `0.9040`
- safety regression guard: `False`

## Safety / provenance

- No NaN/Inf was found in the required R17.3 decomposition fields; the run manifest and summary completed successfully.
- Thrust saturation is audited from `uav*_control_applied.csv:T` (legacy actuator units); no sample reached the 10/70 legacy bounds. Normalized PX4 R9 saturation fields were not enabled in the frozen baseline.
- No DoS, Fault, LSTM, deadband, slew, Eq34, PX4, or 90 s experiment was started.

## Outputs

- `r17_3_config_diff.txt`
- `runtime_provenance.txt`
- `r17_3_speed_demand_summary.csv`
- `r17_3_clamp_summary.csv`
- `r17_3_tracking_summary.csv`
- `r17_3_formation_oscillation_summary.csv`
- `r17_3_velocity_command_hf_summary.csv`
- `r17_3_safety_regression.csv`
- `r17_2_vs_r17_3_speed_demand_waterfall.png`
- `r17_2_vs_r17_3_clamp_provenance.png`
- `r17_2_vs_r17_3_formation_error_0_30.png`
- `r17_2_vs_r17_3_velocity_command_hf.png`
- `r17_2_vs_r17_3_tracking_error.png`
