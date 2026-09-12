# R10.1 nominal spike forensic — Run A/B reproducibility

Two strictly-nominal runs were produced with the same trajectory, seed, and
controller (only the `run_id` differs). Both were verified nominal from the
manifest (`scenario=nominal, dos_enabled=false, faults_enabled=false,
lstm_enabled=false`) and from the one-time `[R10.1 NOMINAL CHECK]` log line.

| quantity | Run A (`R10_1_nominal_A`) | Run B (`R10_1_nominal_B`) |
|---|---|---|
| run validity | nominal (valid) | nominal (valid) |
| requested historical target | 30.24 s | 30.24 s |
| local peak of the +-0.75 s window | 30.6200 s | 29.5400 s |
| dominant edge | 3->1 | 4->1 |
| dominant axis | x | y |
| tick-ordered first-anomaly layer | alignment | alignment |
| final classification | D. Causal alignment boundary | D. Causal alignment boundary |
| residual oscillation | 25.0 Hz, 0.011–0.158 m (85 peaks / +-2 s) | 25.0 Hz, 0.037–0.148 m (81 peaks / +-2 s) |

## What reproduces

1. **Strict nominal validity** — no DoS, no faults, LSTM off (both runs).
2. **A persistent 25.0 Hz limit-cycle oscillation** in the residual formation
   error (~0.15 m peak), not an isolated spike.
3. **The tick-ordered first anomalous layer is the causal-alignment delta**
   (self and neighbor alignment), i.e. category **D (causal alignment
   boundary)**, ahead of the raw-state and continuity-residual signals.

## What does not reproduce

The exact *time / dominant edge / dominant axis* of the largest local excursion
varies (30.62 s / 3->1 / x in Run A vs 29.54 s / 4->1 / y in Run B). This is the
expected signature of an ongoing oscillation rather than a deterministic,
time-fixed transient: the historical "UAV1 ~30.24 s spike" is a single sampled
peak of a standing limit cycle, so its precise location is not a stable
fingerprint.

## Conclusion

Under strict nominal conditions the R9-A "formation spike" is **not** a
deterministic transient at 30.24 s; it is one peak of a persistent ~25 Hz
residual limit cycle whose earliest detectible anomalous quantity is the
causal-alignment delta. This **refines** R10's "neighbor-raw first" finding,
which was derived from DoS-recovery transitions and is therefore not valid
evidence for a nominal residual root cause.
