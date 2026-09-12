# R15 command slew damping

Only velocity-command slew limiting was enabled: 1.0 m/s². Gains, source/controller/publisher rates, speed clamp, topology, and R12 remained unchanged.

- Formation P99 first-difference reduction versus frozen P80: -1.45%.
- Formation RMSE ratio: fleet mean 0.877, single-UAV maximum 1.030.
- R15 raw-to-slew command P99 first-difference reduction: fleet mean 73.67%.
- R15 raw-to-slew command reversal reduction: fleet mean 17.06%.
- Formation 5–25 Hz HF RMS change versus frozen P80: -9.99%.
- Speed RMSE ratio (R15/P80): fleet mean 1.047, maximum 1.056.
- The frozen P80 command logger did not exist, so no baseline command P99 is fabricated; raw-to-slew command metrics are within-run evidence.
- Formation x/y reversal count is unavailable in this first R15 CSV because that run predates the x/y diagnostic fields; it is not interpreted as zero.
- Settling, reversal, spectrum, and 30–40 s plots are provided for the available comparisons.

## Decision

Classification: B — the slew limiter suppresses command spikes strongly, but formation-error P99/HF oscillation is not reduced (and is slightly worse on average). It is not promoted as a final damping solution; no parameter is changed by default.
