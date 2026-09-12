# R11-E.1 source-rate capacity sweep

Nominal scenario; DoS/Fault/LSTM OFF; controller 50 Hz; LATEST_VALID_SNAPSHOT; R11 state fix OFF. Only the requested source feedback rate differs.

## Healthy 50 Hz guard

- Formation RMSE (first 45 s): UAV1=0.1214 m, UAV2=0.0663 m, UAV3=0.1085 m, UAV4=0.0833 m
- Healthy state-age P95 reference: 20.000 ms (legacy `state_age_ms` field).

## P100

- Average source/callback/commit/consume-new/tick: 100.00 / 91.03 / 90.82 / 46.30 / 49.95 Hz.
- Average reuse fraction: 7.31%; consumed 25 Hz formation amplitude: 0.00487 m.
- Gates: source=PASS, callback=FAIL, commit=FAIL, tick=PASS, consume-new=FAIL, reuse=PASS, age=FAIL, no-25Hz=PASS, formation=FAIL.
- Overall: **FAIL**.

## P80

- Average source/callback/commit/consume-new/tick: 80.00 / 79.90 / 79.85 / 49.61 / 49.95 Hz.
- Average reuse fraction: 0.68%; consumed 25 Hz formation amplitude: 0.00203 m.
- Gates: source=PASS, callback=PASS, commit=PASS, tick=PASS, consume-new=PASS, reuse=PASS, age=PASS, no-25Hz=PASS, formation=FAIL.
- Overall: **FAIL**.

## Decision

- **Neither rate passes all gates; retain the 50 Hz healthy source until the ingress architecture is changed.**
- No other source rates, gains, PX4 parameters, filters, or controller logic were tested in this round.
- See `gates_summary.csv` and the eight plots under `plots/` for per-UAV evidence.
