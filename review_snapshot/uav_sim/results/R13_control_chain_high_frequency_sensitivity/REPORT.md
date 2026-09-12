# R13 control-chain high-frequency sensitivity

- Baseline: `/home/lu/uav_sim_results/r11e1_p80_90s`
- Test A: `/home/lu/uav_sim_results/r13_derivative_off_seed13_90s_retry` (`velocity_derivative_gain=0.0`)
- Test B: `/home/lu/uav_sim_results/r13_accel_preview_off_seed13_90s` (`acceleration_preview_time=0.0`)
- Overall causal-test pass: **FAIL**
- Classification: **D. Neither tested term is primary (preview shows partial sensitivity but fails the RMSE/spike guard)**

## Formation spike metrics

- Test A mean P99 first-difference reduction: 4.14%; per-UAV: -3.54%, 21.38%, -7.27%, 5.97%
- Test B mean P99 first-difference reduction: 21.99%; per-UAV: 32.76%, 29.04%, 11.71%, 14.48%
- Test A formation RMSE ratios: 1.598, 0.779, 1.139, 1.195
- Test B formation RMSE ratios: 1.111, 0.515, 1.062, 0.609
- Earliest large measured chain amplification in both opt-in runs: raw state -> velocity command (see `r13_control_chain_summary.csv` and `control_chain_waterfall.png`).

## Guard metrics

- Test A speed/heading/bank RMSE ratios: 1.014, 1.017, 1.005, 0.986 / 0.992, 1.008, 1.010, 0.990 / 1.007, 1.001, 0.998, 0.997
- Test B speed/heading/bank RMSE ratios: 1.043, 1.057, 1.063, 1.043 / 0.906, 0.901, 0.918, 0.902 / 1.004, 1.000, 1.005, 1.004

The P80 state source/consumer chain, 50 Hz controller/publisher, Excel workbook, formation geometry, PX4 parameters, DoS/Fault/LSTM switches, and default production values were left unchanged. Test A and Test B were opt-in and were not combined.
