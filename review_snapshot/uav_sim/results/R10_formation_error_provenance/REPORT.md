# R10 formation-error provenance REPORT

## Representative case: UAV1 at t=17.0200 s

- dominant edge: 3->1
- dominant axis: x
- self continuity residual (max): 0.068973 m
- relative motion residual (max): 33.213160 m
- max source stamp delta: 7020.000 ms
- neighbor set change: True
- predictor transition: 1 -> 0
- alignment clamp transition: 1 -> 0
- classification tags: E_NEIGHBOR_SET_OR_WEIGHT_CHANGE; F_PREDICTOR_STALE_TRANSITION; C_ALIGNMENT_DISCONTINUITY; D_SOURCE_SAMPLE_SKIP_OR_REPLACEMENT; B_RAW_NEIGHBOR_STATE_JUMP

## Q&A

- Q1 dominant axis: x
- Q2 dominant edge: 3->1
- Q3 first-anomalous quantity: neighbor raw x 位置（边 3->1）
- Q4 raw jump explained by velocity: see motion residual
- Q5 source stamp continuity: see source dt plot
- Q6 source sequence reliability: NOTE snapshot.seq is an internal controller counter, not MAVROS header.seq; use source_stamp as authoritative.
- Q7 alignment requested/used age discontinuity: see clamp flag
- Q8 state_alignment_max_age clamp: 1 -> 0
- Q9 predictor/stale transition: 1 -> 0
- Q10 neighbor set / total weight change: True
- Q11 control/atomic/reference ordering: control path reconstructed from edge rows; atomic path requires formation_timing_diagnostics.csv (present=True).
- Q12 shared pattern across top spikes: A_RAW_SELF_STATE_JUMP=19; B_RAW_NEIGHBOR_STATE_JUMP=19; C_ALIGNMENT_DISCONTINUITY=5; D_SOURCE_SAMPLE_SKIP_OR_REPLACEMENT=11; E_NEIGHBOR_SET_OR_WEIGHT_CHANGE=8; F_PREDICTOR_STALE_TRANSITION=5; H_PHYSICALLY_CONSISTENT_RELATIVE_MOTION=6

## Classification counts

- A_RAW_SELF_STATE_JUMP: 19
- B_RAW_NEIGHBOR_STATE_JUMP: 19
- C_ALIGNMENT_DISCONTINUITY: 5
- D_SOURCE_SAMPLE_SKIP_OR_REPLACEMENT: 11
- E_NEIGHBOR_SET_OR_WEIGHT_CHANGE: 8
- F_PREDICTOR_STALE_TRANSITION: 5
- H_PHYSICALLY_CONSISTENT_RELATIVE_MOTION: 6

## Final root-cause classification

G. Multiple causes (A. Raw MAVROS/self state discontinuity, B. Raw neighbor/network state discontinuity, C. Causal alignment discontinuity, D. Neighbor set/weight discontinuity, F. Physically real relative-motion transient)

> R9-A 中最早出现的 formation/state-error 尖峰，具体是由 neighbor raw x 位置（边 3->1） 首先发生变化导致。
