# R10.2 alignment-phase / odd-even tick forensic REPORT

## Run validity

- scenario: nominal
- dos_enabled: False
- faults_enabled: False
- lstm_enabled: False
- r10_2_diagnostics_enabled: True
- valid_for_r10_2: true

## Analysis windows

- global window: 8.0 - 90.0 s
- local forensic window: 29.0 - 31.5 s

## Q&A

- Q1 25 Hz as controller odd/even 2-period: no/partial (max age separation 0.00 ms)
- Q2 control_updated 1/0/1/0: no (toggle 0.11, update fraction 0.94)
- Q3 strongest alignment_used_age odd/even separation: UAV1 (0.00 ms)
- Q4 strongest alignment_delta 25 Hz peak: UAV3 (amp 15.5229)
- Q5 source_stamp_delta: median 20.0 ms, 40ms-class fraction 0.03 (20ms => 50Hz, 40ms => 25Hz, mixed => coupled)
- Q6 callback rate: 47.9 Hz (47.9 => ~50 Hz)
- Q7 snapshot rate: 50.0 Hz
- Q8 control consumption rate: 48.9 Hz
- Q9 all-four gate creates alternate hold: no
- Q10 stable per-UAV new-state mask missing: UAV3 (0.02) [0.01, 0.01, 0.02, 0.02]
- Q11 alignment clamp participation: odd=0 even=0 => no
- Q12 predictor participation: nominal => not expected (not in this CSV)
- Q13 relative alignment delta more aligned with formation error: no/neutral (relative median 0.0711 vs self median 0.1366 m)
- Q14 alignment leads formation error in time: no (best lag 0.0 ms)

## Final classification

G. Relative self-neighbor phase opposition amplifies a smaller alignment oscillation
- primary: Relative self-neighbor opposition amplifies the per-UAV alignment delta; no odd/even alternation (age separation 0.000 ms, clamp odd=0/even=0, toggle 0.11)
- secondary: the apparent 'two levels' are the constant, distinct alignment deltas of UAV1 (≈0.137 m) vs UAV4 (≈0.324 m) — each UAV's age is constant but differs across UAVs — not odd/even ticks; residual 25 Hz is upstream in raw position, passed through unchanged and amplified by relative self-neighbor subtraction

> R10.1 中约 25 Hz 的 nominal formation 振荡，最终由 self-neighbor 相对相减放大；alignment 无奇偶交替，两电平为四机恒定 delta 差异 产生：50 Hz 控制环的 alignment correction 在奇偶 tick 间呈现 无两电平交替（age 奇偶分离 0.000 ms），所谓两电平是 UAV1≈0.137 m 与 UAV4≈0.324 m 的恒定 delta 在 tick 轴上交错，残留 25 Hz 来自上游 raw position 并经相对项放大后传播到 formation error。

## Evidence

- age_separation_max_ms: 0.0
- best_lag_ms: 0.0
- callback_rate_median: 47.91412539643816
- clamp_even: 0
- clamp_odd: 0
- consumption_rate_median: 48.89607221273481
- control_toggle_frac: 0.1088719587122143
- delta_25hz_amps: [5.8634, 5.8971, 15.5229, 6.7849]
- group_ticks: 4070
- missing_fracs: [0.012, 0.013, 0.0197, 0.0172]
- per_uav_delta_medians_m: [0.1368, 0.2604, 0.2038, 0.3244]
- snapshot_rate_median: 49.95120761161259
- source_dt_40ms_frac: 0.032885185886511396
- source_dt_median_ms: 20.000000000010232
- update_fraction: 0.9425061425061425
