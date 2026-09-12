# V6 state-chain diagnostic — offline report

This report reads an already completed nominal run. No ROS/Gazebo run, parameter change, or controller-law change is performed by the analyzer.

Run: `V6_STATE_CHAIN_DIAGNOSTIC_R7_20260912`  
Manifest success: `True`; approach abort: `False`  
Formal audit window: `8.0–90.0 s` (first 8 s excluded).

## F1–F6 summary

| UAV | F1 raw MAVLink | F2 source | F3 observer callback | F4 controller callback | F5 unique snapshot | F6 update | skips | age mean/P95/P99 ms |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| UAV1 | N/A (topic exposed, 0 frames) | 50.00 Hz | 50.00 Hz | 49.98 Hz | 49.80 Hz | 49.43 Hz | 47 | 8.15/8.00/16.00 |
| UAV2 | N/A (topic exposed, 0 frames) | 50.00 Hz | 50.00 Hz | 50.14 Hz | 49.44 Hz | 49.43 Hz | 47 | 17.08/20.00/20.00 |
| UAV3 | N/A (topic exposed, 0 frames) | 50.00 Hz | 50.00 Hz | 50.03 Hz | 49.46 Hz | 49.43 Hz | 47 | 15.76/16.00/16.00 |
| UAV4 | N/A (topic exposed, 0 frames) | 50.00 Hz | 50.00 Hz | 50.15 Hz | 49.68 Hz | 49.43 Hz | 47 | 12.03/12.00/16.00 |

All-four atomic gate: `49.427 Hz`, 4053/4097 groups complete (98.93%), 44 held groups.

Timer: 49.96 Hz; dt mean/std/P95/P99/max = 20.01/1.32/20.00/24.00/36.00 ms.

## Interpretation

- F1 is not numerically available because MAVROS does not advertise a usable raw `mavlink/from` LOCAL_POSITION_NED stream in this setup; the zero count is reported as unavailable, not treated as a 0 Hz PX4 transmitter.
- F2 and F3 remain approximately 50 Hz, so the PX4→MAVROS transport and the independent Python receive path are not the limiting stage.
- The remaining held groups are complete-set timing misses: the controller intentionally does not recompute from an old mixed-time set. The R7 phase adjustment reduces this to approximately 1% while preserving the 50 Hz timer.
- The controller logs report no old-state recomputation. No filters, interpolation, prediction, gains, fixed-time terms, references, DoS/Fault/LSTM settings, or physics/controller frequencies were changed.

## Threshold proportions (formal window)

For each timing quantity, proportions are `>=20/40/60/80 ms`; this is a tail audit, not a tolerance rewrite.

| UAV | F3 callback dt >=20/40/60/80 [%] | F5 state age >=20/40/60/80 [%] | F6 controller cost >=20/40/60/80 [%] |
|---|---:|---:|---:|
| UAV1 | 57.65/0.00/0.00/0.00 | 0.02/0.00/0.00/0.00 | 0.00/0.00/0.00/0.00 |
| UAV2 | 57.33/0.00/0.00/0.00 | 19.51/0.00/0.00/0.00 | 0.00/0.00/0.00/0.00 |
| UAV3 | 57.65/0.00/0.00/0.00 | 0.22/0.00/0.00/0.00 | 0.00/0.00/0.00/0.00 |
| UAV4 | 57.60/0.00/0.00/0.00 | 0.10/0.00/0.00/0.00 | 0.00/0.00/0.00/0.00 |

## V5 comparison

| UAV | V5 timer rows | V5 updates | V5 skips | V5 update rate [Hz] | R7 update rate [Hz] |
|---|---:|---:|---:|---:|---:|
| UAV1 | 4030 | 3975 | 55 | 48.48 | 49.43 |
| UAV2 | 4030 | 3975 | 55 | 48.48 | 49.43 |
| UAV3 | 4030 | 3975 | 55 | 48.48 | 49.43 |
| UAV4 | 4030 | 3975 | 55 | 48.48 | 49.43 |

## Test status

- Test A (nominal 90 s, full controller): completed with manifest success and 4500/4500 formal samples per UAV.
- Test B (same PX4/Gazebo/MAVROS with heavy controller removed): not run in this audit; F1 remains unavailable because the raw MAVLink topic is not exposed. The independent observer measurements are valid for F2/F3 but are not mislabeled as a no-control Test B.
- Host scheduling policy was not changed. The host has 32 logical CPUs; continuous per-process CPU sampling was not part of R7, so no stronger scheduler claim is made.
