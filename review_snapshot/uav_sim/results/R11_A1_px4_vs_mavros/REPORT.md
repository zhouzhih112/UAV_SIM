# R11-A.1 PX4 estimator versus MAVROS bridge diagnostic

scenario=nominal
dos_enabled=false
faults_enabled=false
lstm_enabled=false
controller_behavior_modified=false

This is a diagnostic-only analysis of the completed R11-A Run E/F records. No controller, PX4 parameter, MAVROS configuration, alignment, filter, gain, or simulation rate was changed.

## Validity

- valid_for_r11_a1: `True`
- runs: `R11_nominal_E, R11_nominal_F`
- mission window: `[8, 88] s`
- resampled rate: `100 Hz`

## PX4 internal source and frame convention

PX4 ULog topic: `vehicle_local_position` (high-rate uORB local-position estimate). ULog `timestamp` is converted from microseconds to seconds and mapped to mission time by `timestamp_us/1e6 - experiment_start_ros_time`. PX4 NED→ENU conversion: `x=y_ned`, `y=x_ned`, `z=-z_ned`; velocities use the same swap/sign. See `frame_transform_summary.csv`.

Sampling rates, dt histograms, and the mandated linear resampling rate are in `rate_summary.csv`; no row-number alignment or high-order interpolation was used.

## Layer result

Classification: **D. Output-rate / sampling alias**

Strongest median 24–26 Hz position cell: UAV1 axis `x`.

| layer | median 24–26 Hz amplitude [m] |
|---|---:|
| gazebo | 0.00060279388 |
| px4_internal | 1.5551868e-05 |
| mavros | 0.028384512 |
| controller_raw | 0.028384512 |

| residual | median 24–26 Hz amplitude [m] |
|---|---:|
| px4_minus_gazebo | 0.00065020628 |
| mavros_minus_px4 | 0.029242501 |
| controller_raw_minus_mavros | 0 |

The complete per-UAV/axis values are in `per_uav_axis_spectrum.csv` and `layer_residual_spectrum.csv`. Coherence and phase at 25 Hz are in `coherence_summary.csv`.

## Required answers

1. First stable ~25 Hz layer: **D. Output-rate / sampling alias**.
2. Strongest UAV/axis: **UAV1 / x**.
3. PX4/MAVROS amplitude ratio: see the per-axis CSV; strongest cell ratio is MAVROS/PX4=`1825.1513`.
4. PX4→MAVROS coherence and phase at 25 Hz for the strongest cell: R11_nominal_E: coherence=0.837882, phase=-76.4514 deg; R11_nominal_F: coherence=0.817317, phase=134.746 deg.
5. MAVROS−PX4 residual: `0.029242501` m at 24–26 Hz in the strongest cell.
6. Position versus velocity: see `velocity_position_comparison.png` and the signal_type rows in the spectrum CSV.
7. Cadence/alias check: MAVROS odometry has a 50 Hz header-stamp source cadence while the recorder callback is about 200 Hz. The 24–26 Hz residual is at half that source rate, with alternating-residual correlation 0.966844. See `rate_summary.csv` and `timestamp_basis_summary.csv`; all layers were independently timestamped and linearly resampled to 100 Hz.
8. Frame conversion: NED→ENU swap/sign is explicit above and in `frame_transform_summary.csv`; no controller transform was changed.
9. First appearance is not in the PX4 internal estimator: its 24–26 Hz amplitude is 1.5551868e-05 m, versus 0.028384512 m in MAVROS. The controller raw copy is exactly equal to MAVROS (residual amplitude 0.028384512 m). The first observable artifact is therefore the MAVROS output stream, with the exact half-rate alternating pattern supporting classification D rather than A/C.
10. Minimal-fix evidence: **diagnostic evidence is complete; no fix was applied and no R11-A.2 repair was started.**

Estimator validity/reset transitions are listed in `estimator_validity_resets.csv`; this report does not modify EKF or MAVROS parameters.
