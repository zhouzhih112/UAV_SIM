# R11-E state ingress throughput forensics

- Nominal only; DoS/Fault/LSTM OFF; SOURCE_SIDE_FIXED; LATEST_VALID_SNAPSHOT.
- Controller parameters, PX4, source rate, Excel, topology, and filters were not changed.

## Pipeline result

- MAVROS source rate (diagnostics-on run): 125.000 Hz
- Controller callback-enter rate: 59.897 Hz
- Atomic snapshot commit rate: 59.537 Hz
- Consume-new rate: 32.014 Hz
- Commit retention: 99.40%; consume-new/tick retention: 53.77%.
- Primary classification: **A. ROS/Python callback ingress starvation**

## Diagnostic load comparison

- Callback-enter mean rate diagnostics-on/off: 59.897 / 66.361 Hz
- Consume-new mean rate diagnostics-on/off: 32.014 / 34.088 Hz
- The stripped run gives only a partial callback recovery; the dominant loss remains before cache commit.
- Independent MAVROS source seq gaps: 0; controller callback seq gaps: 11219 total (queue_size=1), so queue/drop evidence is present at controller ingress.
- Controller callback exec P95/P99 (diagnostics-on mean across UAVs): 1.421 / 3.470 ms.
- Diagnostics-on controller CPU mean/P95/max: 99.52 / 111.58 / 114.02%; controller threads max: 112.

## Control-parameter sufficiency

- The audit is descriptive only; no gain sweep was performed.
- Current decision: **PARAMETERS_SUFFICIENT_FOR_CURRENT_DIAGNOSIS**. Limiter activity is low and heading/bank/speed tracking remains finite in the diagnostics-on run; this is not a gain-optimality claim.
- Do not enter gain sufficiency validation until callback, commit, and consume-new rates are stable.

## Final classification

Ingress: approximately 125.0 Hz source state falls to 59.9 Hz at callback enter, then 32.0 Hz at consume-new; primary bottleneck is A. ROS/Python callback ingress starvation.
Parameters: state timing is not yet proven stable; no evidence justifies gain changes in this round.
