# R17 paper-RFTCC alignment report

## Outcome

`PAPER_GRAPH_ONLY` passed its 30 s P80 nominal gate. The run used one virtual
leader, the four fixed offsets, the explicit seven-edge directed graph,
unnormalized Eq. (24)/(26) error, Eq. (19) link estimates, and Eq. (21)--(23)
virtual-neighbor semantics. Control commands deliberately remained on the
legacy baseline, so this is a semantic/diagnostic validation and not a claim
that Eq. (30)--(47) is running.

The validated run is
`/home/lu/uav_sim_results/r17_paper_graph_only_p80_seed13_30s_retry`.
Its manifest reports success, no approach abort, P80 state ingress, a fixed
50 Hz controller, and 1500 formal reference samples per UAV on `[0,29.98]`.
DoS, actuator faults, LSTM, R12 event-driven control, and R13--R16 were off.

## Runtime and source authority

- Clean snapshot: `/tmp/uav_window_review/review_snapshot/uav_sim`
- Isolated ROS overlay: `/tmp/r17_catkin_ws`
- Runtime wrapper source:
  `/tmp/r17_catkin_ws/src/uav_sim/scripts/resilient_trajectory_controller.py`
- Dirty user workspace `/home/lu/catkin_ws/src/uav_sim` was not modified.
- Branch: `review/paper-rftcc-alignment-r17`

The first two attempts are invalid setup attempts and are not experimental
evidence. The retry is the first run whose ROS wrappers were verified to point
at the clean R17 snapshot.

## Reference consistency and unique leader

The workbook is a single leader plus fixed offsets to floating-point accuracy.
Across all 18,001 rows, the leader-candidate spread norm has maximum
`1.4211e-14 m`, P95 `7.1054e-15 m`, and RMS `5.3437e-15 m`.

The authoritative paper-mode position reference is published once on
`/uav_sim/virtual_leader/reference` and reconstructed as
`R_i = X_0 + D_i0`. The four legacy follower messages remain only for atomic
handoff/timing and non-position metadata compatibility; they are not four
independent position authorities in paper mode. The flight log independently
revalidated both single-leader spread and reconstruction error as exactly zero
at stored precision.

The fixed offsets are a four-follower engineering extension:

- UAV1: `(0, -40, 0) m`
- UAV2: `(-12, 0, 0) m`
- UAV3: `(-24, 40, 0) m`
- UAV4: `(-36, 80, 0) m`

The paper example uses three followers and time-varying offsets; the current
mission uses four followers and constant offsets (`Ddot_i0 = 0`). Every
`D_ij` is generated only as `D_i0 - D_j0`; the logged identity error is zero.

## Sparse graph and cooperative error

The paper diagnostic path contains only these directed information links:

```text
UAV1 <- UAV3, UAV4
UAV2 <- UAV1, UAV4
UAV3 <- UAV1
UAV4 <- UAV2, UAV3
```

UAV2 and UAV3 additionally have explicit leader pins. No non-graph follower
edge appeared in the output. The cooperative error is the unnormalized sum;
the unit test with two one-metre edge errors returns two metres, not one.
Flight-log recomputation produced zero maximum discrepancy for every edge
error and every total graph sum.

Because this phase is `PAPER_GRAPH_ONLY`, the actual command output remains the
legacy controller and therefore its internal all-to-all/legacy weighting path
still exists by design. It has not been mislabeled as Eq. (26). A future
paper outer-control mode must consume only the new sparse path and must not
call the legacy cooperative velocity command.

## Link estimator and virtual neighbor

The paper diagnostic uses Eq. (19) directly with `p=1.4`, `q=0.6`, `c1=0.6`,
and `c2=0.4`. It is discretized with explicit Euler at each controller
calculation, plus a target-crossing guard that lands exactly on binary
`a_ij`; no exponential stale-age factor is applied to `a_hat`.

All nine estimates (seven follower links plus two leader pins) converged from
zero to one. The worst 1e-6 convergence time was `4.40 s`, below the theoretical
fixed-time bound `8.01594 s`, and the final range was `[1,1]`.

Under nominal communication, Eq. (21)--(23) correctly makes virtual and actual
neighbor states identical (maximum logged discrepancy zero). DoS semantics are
unit-tested: x extrapolates with the last successful x velocity, y/h hold, and
recovery immediately accepts the actual state. DoS was not activated in this
flight, as required by the phase gate.

## Numerical validity and flight result

- Reference, edge, and link CSVs contain no NaN/Inf.
- Start crossing spread: `0.07642 s` (limit `0.15 s`).
- Relative formation error at start: `1.17859 m` (limit `2 m`).
- First formal controller latency: `19.11 ms`.
- Paper tracking RMSE over controller computations: UAV1 `5.490 m`, UAV2
  `5.480 m`, UAV3 `5.460 m`, UAV4 `5.468 m`.
- Legacy formation RMSE after the 8 s evaluation gate: `0.050--0.067 m`.

The paper diagnostic files contain 1539 control computations per UAV, versus
1500 formal reference samples. This is intentional logging-domain separation:
the 50 Hz controller can recompute while holding the latest atomic reference,
so experiment-time values repeat. These rows are not reported as extra
reference samples. The formal synchronized grid remains complete and unique.

`paper_tracking_error = X_i - X_0 - D_i0` is an absolute mission-translation
error. The legacy formation norm measures relative shape. They do not describe
the same problem: the run can have about 5.5 m absolute tracking RMSE while
retaining centimetre-scale relative formation error.

This graph-only run does **not** demonstrate reduced tracking oscillation over
P80, nor should it: the command output was intentionally the unchanged legacy
baseline. It validates the paper-aligned signals that a future outer loop would
consume without confounding the result with a new control law.

## Eq. (30)--(47) gate

Eq. (30)--(34) was not implemented because its real inputs are incomplete.
Missing or unvalidated quantities include a unique paper-model mapping for
`s,b,c`, whole-aircraft aerodynamic coefficients, actual sideslip, measured
physical thrust, virtual-neighbor acceleration, `a_hat_ddot`, and consequently
validated `F1` and `G1`. The active Standard VTOL uses Gazebo LiftDragPlugin
surface models, not the paper's whole-aircraft polynomial coefficient model.

`paper_outer_loop_terms.csv` is therefore header-only. No `F1=0`, `G1=I`,
copied paper-airframe coefficients, zero acceleration, or zero `a_hat_ddot`
was fabricated. `PAPER_OUTER_PX4_INNER` and `PAPER_FULL_RFTCC` fail closed with
`BLOCKED_EQ34_MODEL_PARAMETERS`.

The current PX4 path accepts MAVROS attitude/thrust targets and lets PX4 close
the inner loop. It is not the direct aileron/elevator/rudder controller in
paper Eqs. (35)--(41), and the adaptive fault estimator in Eqs. (42)--(47) is
not implemented.

## Classification

The result is a **paper-consistent engineering implementation through graph
semantics**, not a paper-exact four-UAV RFTCC reproduction. Exact and extended
parts are enumerated in `implementation_classification.yaml`; missing dynamics
are enumerated in `model_parameter_inventory.md`.

Phase stop is enforced here. No DoS/fault run, 90 s paper outer-loop run, gain
tuning, LSTM, or HIL was started.
