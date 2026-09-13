# R17.4 along-track gain dense sweep

Only `along_track_position_boost` was scanned. `position_gain=0.22` and all controller, graph, rate, clamp, PX4, workbook, scenario, and state-chain settings were frozen. No default parameter was changed.

## Batch status

`/home/lu/uav_sim_results/r17_4_along_track_gain_sweep/batch_status.csv`

## Classification

**B. Broad acceptable plateau found**

- completed runs: `12/13`
- reconstruction-valid runs: `12`
- hard-guard eligible runs: `5`
- Pareto members: `5`

## Hard guards

Eligible requires reconstruction PASS, success/abort/safety PASS, fleet tracking ratio ≤1.20, every UAV tracking ratio ≤1.25, fleet speed RMSE ≤0.35 m/s and ≤1.30× baseline, and formation ratio guards.

## Recommended candidates

| rank | along gain | tracking ratio | clamp fraction | RMSE(Vd−Vref) | HF ratio | score |
|:--|--:|--:|--:|--:|--:|--:|
| 1 | 0.16 | 1.1780 | 88.20% | 2.2645 | 1.0030 | 1.0395 |
| 2 | 0.18 | 1.1473 | 90.20% | 2.2749 | 1.1264 | 1.0503 |
| 3 | 0.20 | 1.1124 | 91.40% | 2.2788 | 1.0717 | 1.0157 |

## Sweep answers

- Hard-guard eligible gains: `0.16, 0.18, 0.20, 0.24, 0.28`.
- Best tracking (including the reused baseline): `0.28` (ratio 1.0000).
- Lowest minimum-speed clamp among completed runs: `0.00` (72.40%); lowest among eligible runs: `0.16` (88.20%).
- Closest `Vd` to `Vref` in 20–30 s: `0.00` (RMSE 2.1716 m/s).
- Lowest formation HF RMS ratio: `0.10` (ratio 0.8789).
- No completed candidate reaches the suggested 90 s pre-screen (`clamp <= 50%`, `Vd−Vref` reduction >= 20%, HF ratio <= 1.00); a 90 s run is intentionally not started.
- The sweep supports R17.2’s over-strong total along-track feedback diagnosis: reducing the duplicate boost lowers clamp and `Vd−Vref`, while the low-gain tail fails the tracking guard.
- The guarded interval is approximately `0.16–0.24`; the rule-based first candidate for user confirmation is `0.16` (lowest clamp among eligible), not an automatic writeback.
- `position_gain=0.22` was not retuned in R17.4; this sweep does not justify changing it.

## Outputs

- The full numerical table is `r17_4_gain_sweep_summary.csv`; endpoints R17.2=0.28 and R17.3=0.00 were reused.
- No candidate is automatically written back to the production default.
- Do not start a 90 s validation until the user confirms a candidate.
