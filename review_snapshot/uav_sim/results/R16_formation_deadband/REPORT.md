# R16 formation deadband audit

Only smooth horizontal formation deadband was enabled: inner=0.05 m, outer=0.10 m. R15 slew limiting was OFF and all gains/rates/topology/reference/PX4 settings remained frozen.

- Formation sign-reversal reduction (x+y total): 25.01%.
- Sign-reversal reduction by axis: x 25.07%, y 16.00%.
- Formation P99 first-difference reduction: -3.27%.
- Formation 5–25 Hz HF RMS reduction: 5.15%.
- Rolling 1 s peak-to-peak reduction: -14.11%.
- Formation RMSE ratio: fleet mean 1.101, maximum 1.561.
- Deadband residence and entry/exit counts are in `r16_deadband_residence_summary.csv`.
- Total >=0.5 s deadband holds: baseline 2, R16 1; R16 active-state transitions: x 2556, y 100.
- The smooth transition is continuous; active-state crossings are frequent on x but do not create a hard output jump. This is not classified as hard boundary chatter.

## Decision

Classification: B — the deadband gives a modest x/y sign-rate and HF improvement, but it does not meet the oscillation targets and increases formation RMSE substantially for UAV1/UAV3.
