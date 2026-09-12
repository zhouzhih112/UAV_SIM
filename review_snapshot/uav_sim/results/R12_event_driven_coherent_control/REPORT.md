# R12 event-driven coherent control

- Formal run: `/home/lu/uav_sim_results/r12_event_driven_coherent_control_seed13_90s_attempt2`
- Baseline: `/home/lu/uav_sim_results/r11e1_p80_90s`
- Overall: **FAIL**

## Result

- Fleet mean formation RMSE ratio: `0.874`.
- Fleet maximum-error ratio: `0.933`.
- Mean P99 derivative-spike reduction: `14.8%`.
- Mean maximum-spike reduction: `-31.9%`.
- Sync-age P95/P99: `12.0 / 12.0 ms`.
- Publish rate and P95/P99 interval: `50.00 Hz`, `20.0 / 24.0 ms`.
- Command compute/measurement age P95: `204.0 / 228.0 ms`.

See the CSV summaries and `plots/` for measured results.
No controller gain, filter, PX4 parameter, Excel workbook, formation geometry, or scenario schedule was changed.
