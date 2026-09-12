# R10.2 alignment-phase / odd-even tick forensic REPORT

This report answers the R10.2 question — *why does the 50 Hz control loop's
alignment correction form a ~25 Hz two-level alternation?* — using two
independent nominal runs (Run C, Run D) recorded with the new R10.2
controller-tick phase diagnostics. Per-run breakdowns are in `REPORT.md`
(top level = Run C) and `run_D/REPORT.md` (Run D).

## Run validity

| | Run C | Run D |
|---|---|---|
| scenario | nominal | nominal |
| dos_enabled | false | false |
| faults_enabled | false | false |
| lstm_enabled | false | false |
| r10_2_diagnostics_enabled | true | true |
| r10_diagnostics_enabled (edge CSV) | true | true |
| valid_for_r10_2 | **true** | **true** |

## Headline result

**The alignment correction does not form a 25 Hz two-level alternation.**
In both runs, every UAV's alignment age is parity-stable to the resolution of
the recording (odd/even median separation **0.000 ms**), the alignment delta
does not alternate between ticks, and there is no 25 Hz signal anywhere
upstream of the alignment layer (source ~50 Hz, callback ~48-50 Hz, snapshot
~50 Hz, consumption ~49 Hz, no gate toggle, clamp on ≤4 of ~4000 ticks).

The "two levels" (~0.196 m / ~0.262 m) that R10.1 attributed to a single
`self_alignment_delta` beating at 25 Hz are in fact the **constant, distinct
alignment deltas of two different UAVs** (each UAV's age is constant but
differs across UAVs because its Odom/source phase is fixed but different).
Interleaved on the 50 Hz tick axis, two UAVs' constant deltas read as a
two-level signal. Crucially, *which* UAV carries *which* level changes from
run to run:

- Run C delta medians: UAV1 0.142 m, UAV2 **0.196 m**, UAV3 **0.260 m**, UAV4 0.071 m
- Run D delta medians: UAV1 0.137 m, UAV2 0.260 m, UAV3 0.203 m, UAV4 0.324 m

so the two levels are a per-run phase artifact, not a stable 25 Hz alternation.

The small genuine ~25 Hz residual that does reach the formation error is
carried **upstream, in the raw Odom position** (a 20-30 Hz band is present in
`raw_position_*` but essentially absent from velocity). The constant-age
alignment passes it through unchanged, and the relative self-neighbor
subtraction can amplify it (Run C edge 3→1: relative 0.455 m vs self 0.142 m)
but not always (Run D: relative 0.071 m vs self 0.137 m).

## Q&A

| Q | Question | Run C | Run D |
|---|---|---|---|
| Q1 | 25 Hz as controller odd/even 2-period | **no** (age sep 0.00 ms) | **no** (age sep 0.00 ms) |
| Q2 | control_updated 1/0/1/0 | **no** (toggle 0.07, update 0.96) | **no** (toggle 0.11, update 0.94) |
| Q3 | strongest age odd/even separation | UAV1 0.00 ms (all zero) | UAV1 0.00 ms (all zero) |
| Q4 | strongest delta 25 Hz peak | UAV2 (27.9) | UAV3 (15.5) |
| Q5 | source_stamp_delta 20/40/mixed | 20 ms (40ms frac 0.01) → 50 Hz | 20 ms (40ms frac 0.03) → 50 Hz |
| Q6 | callback rate | 48.1 Hz (~50 Hz) | 47.9 Hz (~50 Hz) |
| Q7 | snapshot rate | 49.5 Hz | 50.0 Hz |
| Q8 | control consumption rate | 49.2 Hz | 48.9 Hz |
| Q9 | all-four gate alternate hold | **no** | **no** |
| Q10 | stable per-UAV mask missing | UAV2 0.02 [0.01,0.02,0.01,0.00] | UAV3 0.02 [0.01,0.01,0.02,0.02] |
| Q11 | alignment clamp participation | 4 ticks (odd=3 even=1) → negligible | **0 ticks** → no |
| Q12 | predictor participation | nominal → not expected | nominal → not expected |
| Q13 | relative delta more aligned than self | **yes** (0.455 vs 0.142 m) | neutral (0.071 vs 0.137 m) |
| Q14 | alignment leads formation error | **no** (best lag 0.0 ms) | **no** (best lag 0.0 ms) |

## Final classification

**G. Relative self-neighbor phase opposition amplifies a smaller alignment oscillation**

- **primary:** the formation error is built from the relative (self − neighbor)
  alignment term, where the constant per-UAV alignment deltas combine; there is
  no odd/even alternation (age separation 0.000 ms, no clamp, no gate toggle).
- **secondary:** the apparent "two levels" are the constant, distinct alignment
  deltas of two different UAVs (not odd/even ticks of one UAV); the residual
  25 Hz is upstream in the raw position, passed through unchanged and
  amplified by the relative self-neighbor subtraction.

Refuted mechanisms: A (source is 50 Hz, not 25 Hz), B (no UAV skips frames),
C (no 1/0/1/0 gate), D (no odd/even state age), E (clamp on ≤4 ticks), F (no
40 ms relay replacement).

## Evidence (Run C)

- age_separation_max_ms: 0.0
- per_uav_delta_medians_m: [0.1421, 0.1963, 0.2598, 0.0713]
- per_uav_age_medians_ms: [8, 12, 16, 4]
- callback_rate_median: 48.1 Hz
- snapshot_rate_median: 49.5 Hz
- consumption_rate_median: 49.2 Hz
- control_toggle_frac: 0.07
- update_fraction: 0.96
- clamp_odd/even: 3 / 1
- source_dt_median_ms: 20.0
- source_dt_40ms_frac: 0.01
- best_lag_ms: 0.0
- relative (3→1) median 0.455 m vs self 0.142 m

## Evidence (Run D)

- age_separation_max_ms: 0.0
- per_uav_delta_medians_m: [0.1368, 0.2604, 0.2038, 0.3244]
- per_uav_age_medians_ms: [8, 16, 12, 20]
- callback_rate_median: 47.9 Hz
- snapshot_rate_median: 50.0 Hz
- consumption_rate_median: 48.9 Hz
- control_toggle_frac: 0.11
- update_fraction: 0.94
- clamp_odd/even: 0 / 0
- source_dt_median_ms: 20.0
- source_dt_40ms_frac: 0.03
- best_lag_ms: 0.0
- relative (3→1) median 0.071 m vs self 0.137 m

---

R10.1 中约 25 Hz 的 nominal formation 振荡，最终由 self-neighbor 相对相减放大（alignment 无奇偶交替，两电平为四机恒定 delta 差异） 产生：50 Hz 控制环的 alignment correction 在奇偶 tick 间呈现 无两电平交替（age 奇偶分离 0.000 ms），所谓两电平是多架 UAV 的恒定 delta 在 tick 轴上交错，残留 25 Hz 来自上游 raw position 并经相对项放大后传播到 formation error。
