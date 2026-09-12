# R14 velocity-command gain tests

Frozen P80 baseline was not rerun. Test C changes only velocity_gain 0.65 -> 0.45; Test D changes only formation_gain 0.30 -> 0.15.

## Findings

- Test C formation P99 first-difference reduction: 8.44%; mean formation RMSE ratio: 0.870; max formation RMSE ratio: 1.222.
- Test C speed RMSE ratio: 1.071 (max); guard: FAIL.
- Test D formation P99 first-difference reduction: 7.31%; mean formation RMSE ratio: 1.159; max formation RMSE ratio: 1.382.
- Test D speed RMSE ratio: 1.003 (max); guard: FAIL.
- Mean term P99 first-difference (Test C): tracking 2.918, formation 0.293, velocity 0.348; tracking is the largest measured term contribution.
- Mean term P99 first-difference (Test D): tracking 4.182, formation 0.116, velocity 0.545.
- Baseline velocity-command P99 is unavailable because the frozen P80 run predates the R14 logger; it is not fabricated from other signals.
- The causal term CSVs in this directory identify whether tracking_term, formation_term, or velocity_term is the first high-frequency contributor.

## Decision

- Test C: FAIL — formation P99 reduction is below the 30% target and the speed/formation per-UAV guards fail.
- Test D: FAIL — formation RMSE worsens and the formation guards fail.
- Primary classification: F. Evidence insufficient for A/B/C/D/E because the frozen baseline has no velocity-command term logger. No gain is promoted to production.
