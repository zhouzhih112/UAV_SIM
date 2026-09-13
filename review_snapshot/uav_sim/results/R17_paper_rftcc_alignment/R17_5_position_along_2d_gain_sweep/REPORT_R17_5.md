# R17.5 position/along 2-D gain sweep

Only `position_gain` and `along_track_position_boost` were overridden at launch. All other gains, rates, state chain, graph, PX4, workbook, scenario, and clamp settings remained frozen. Production defaults remain `0.22` and `0.28`.

## Validity

- batch status: `/home/lu/uav_sim_results/r17_5_position_along_2d_gain_sweep/batch_status.csv`
- candidate combinations satisfying `0.24 <= K_eff <= 0.38`: `38`
- completed metric runs: `37/38`
- reconstruction/safety-valid hard-guard candidates: `0`
- 90 s pre-screen candidates: `0`
- baseline reconstruction valid: `True`; baseline safety valid: `True`

## Classification

**E. Structural limit reached**

Secondary diagnosis: `D. Gain allocation matters strongly`.

## Hard guards and recommendations

Hard guards: tracking ratio ≤1.15, per-UAV tracking ratio ≤1.20, speed RMSE ≤0.35 m/s and ≤1.30× baseline, formation ratio ≤1.20, per-UAV formation ratio ≤1.30, reconstruction and safety PASS.

No candidate passed the hard guards; no candidate is recommended.

## Required answers

- Best tracking point: `P020_A018`, ratio `1.1829`.
- Lowest clamp point: `P016_A008`, clamp `75.80%`.
- Lowest RMSE(Vd−Vref): `P014_A010`, `2.1836 m/s`.
- Lowest formation HF ratio: `P018_A012`, `0.8832`.
- Hard-guard candidates: ``.
- 90 s pre-screen candidates: `none`.
- Same-`K_eff` allocation comparison:

| K_eff | points | tracking spread | clamp spread | Vd spread | HF spread |
|--:|--:|--:|--:|--:|--:|
| 0.24 | 5 | 0.0264 | 0.0080 | 0.0092 | 0.1156 |
| 0.26 | 6 | 0.0256 | 0.0140 | 0.0114 | 0.0929 |
| 0.28 | 6 | 0.0167 | 0.0180 | 0.0146 | 0.1428 |
| 0.30 | 6 | 0.0393 | 0.0200 | 0.0093 | 0.2827 |
| 0.32 | 5 | 0.0143 | 0.0160 | 0.0105 | 0.0992 |
| 0.34 | 4 | 0.0090 | 0.0180 | 0.0065 | 0.1453 |
| 0.36 | 3 | 0.0116 | 0.0160 | 0.0079 | 0.0756 |
| 0.38 | 2 | 0.0004 | 0.0020 | 0.0033 | 0.1252 |

- The same-`K_eff` comparisons are used to distinguish total-gain and allocation effects; see `r17_5_metric_vs_keff.png`.
- Constrained Pareto front: none, because zero candidates passed the hard guards; the raw completed-point tradeoff is shown in the Pareto plots.
- Stable hard-guard plateau: none. The best tracking ratio is still 1.1829 (>1.15), and the lowest clamp is 75.80% (>50%).
- A structural tracking/speed/clamp tradeoff remains after the 2-D allocation scan. Same-`K_eff` HF spreads (for example 0.2827 at K_eff=0.30) make allocation effects non-negligible, hence the secondary D diagnosis.
- The only failed combination was `P020_A008`, a PX4 fixed-wing transition failure; it is excluded from all ranking.
- If no pre-screen candidate exists, the static-gain search is considered exhausted and the next step is structural along-track feedback merging, not a wider sweep.
- No 90 s run was started, no production default was changed, and no gain was written back automatically.

## Outputs

- `r17_5_2d_gain_sweep_summary.csv`
- `r17_5_safety_summary.csv`
- `r17_5_metric_vs_keff.png`
- `r17_5_heatmap_tracking_ratio.png`
- `r17_5_heatmap_clamp_fraction.png`
- `r17_5_heatmap_vd_ref_rmse.png`
- `r17_5_heatmap_formation_hf_ratio.png`
- `r17_5_pareto_tracking_vs_clamp.png`
- `r17_5_pareto_tracking_vs_speed_demand.png`
- `r17_5_pareto_tracking_vs_hf.png`
