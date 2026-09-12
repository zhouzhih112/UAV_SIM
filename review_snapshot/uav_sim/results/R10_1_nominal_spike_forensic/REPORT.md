# R10.1 nominal spike forensic REPORT

## Run validity

- scenario: nominal
- dos_enabled: False
- faults_enabled: False
- lstm_enabled: False
- valid_for_nominal_forensic: true
## Historical vs current local peak

- requested target (R9-A historical): 30.24 s
- nearest control tick to target: 30.2400 s
- actual local peak (max |delta| in +-0.75 s): 30.6200 s
- classified tick: 30.6200 s

## Dominant edge / axis

- dominant edge: 3->1
- dominant axis: x
- edge contribution (|weighted error|): 3->1=0.1707, 4->1=0.1454

## First anomaly (tick-ordered)

- first anomaly: neighbor 对齐校正 (alignment) at 30.4200 s
- tick-ordered (time, layer, signal):
    - 30.4200 s  alignment  neighbor 对齐校正
    - 30.4200 s  alignment  self 对齐校正
    - 30.5400 s  self_raw  self 连续性残差

## Oscillatory context

- residual is a persistent limit-cycle oscillation, NOT an isolated spike: 85 peaks in +-2 s, norm range 0.0107..0.1580 m, median peak period 0.040 s (25.0 Hz)

## Q&A

- Q1 run strictly nominal (DoS/Fault/LSTM off): yes
- Q2 historical R9 ~30.24 s local spike in this run: 30.6200 s
- Q3 dominant edge: 3->1
- Q4 dominant axis: x
- Q5 first anomalous layer: alignment
- Q6 tick-ordered (not tag-priority): yes
- Q7 source stamp delta: 80.000 ms
- Q8 source gap class: >50 ms
- Q9 predictor active: 0
- Q10 alignment clamp transition: none
- Q11 edge weight change: False
- Q12 raw jump explained by velocity: see motion residual (max 0.131923 m)
- Q13 control/atomic/reference ordering: control and atomic are plotted; reference requires paper offline output (present=True).
- Q14 supports R10 'neighbor raw first' or overturns: neighbor 对齐校正

## Final classification

D. Causal alignment boundary
- ordering (primary/secondary/tertiary): neighbor 对齐校正(alignment)

> 在严格 nominal 条件下，UAV1 约 30.62 s 残余 formation spike 的最早异常量是 neighbor 对齐校正（alignment 层），发生于 30.420 s，因此当前最可能根因是 D. Causal alignment boundary。

> R10 prior result (DoS combined run): provenance diagnostics were validated against known DoS recovery transitions; those results are NOT valid as nominal residual root-cause evidence.
