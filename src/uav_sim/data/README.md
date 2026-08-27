# Four-aircraft ROS VTOL workbook

`UAV_dataset_4uav_ros_vtol_combined.xlsx` is the default closed-loop reference.
Its reproducible MATLAB source is
`../generate_UAV_dataset_4uav_ros_vtol_reference.m`. The first eight seconds
use a fifth-order C2 connector from the physical fixed-wing handoff state to
the periodic reference, including consistent position integration and angular
first differences. The handoff reference starts at 14 m/s and accelerates
smoothly into the periodic 20 m/s cruise reference over the first eight seconds.
For a headless export, run
`../scripts/generate_fixed_wing_demo.py --profile smooth-reference`.
It contains four vehicle worksheets: `UAV1`, `UAV2`, `UAV3`, and `UAV4`. Each has 18,001
samples from 0 to 90 seconds at 200 Hz (0.005-second spacing). The additional `Communication_Links` worksheet contains directed link labels and is not replayed as vehicle state.

- `Communication_Links` contains 18,001 samples of the directed UAV1-UAV4
  adjacency values `a12` through `a43`.

Its `x/y/h/V/attitude` columns remain smooth during event windows.
`Fault_Flag`, `DoS_Flag`, and `Communication_Links` schedule online ROS
injection; they do not pre-disturb the reference. During a fault the online
controller path applies `u_applied = rho .* u_pre + ubar`. During DoS the
selected sender-to-receiver ROS state link stops publishing.

For publication runs, the state and control columns in this workbook remain the
reference, while `config/paper_scenarios.yaml` is the authoritative event
schedule. `paper_experiment.py` replaces the workbook flags in memory and
publishes the configured nine directed DoS events plus three persistent
documented actuator faults. It does not modify this workbook on disk. Each run
records the workbook SHA256 and a resolved copy of the YAML configuration, so
the exact inputs can be identified later.

## State columns

| Column | Meaning used by `uav_sim` | Unit |
|---|---|---|
| `Time` | Excel replay time | s |
| `x`, `y`, `h` | world position; x/y are horizontal and `h=z` is positive upward | m |
| `V` | forward/air speed | m/s |
| `chi` | course/heading angle | rad |
| `gamma` | flight-path angle | rad |
| `mu` | bank angle | rad |
| `alpha` | angle of attack | rad |
| `beta` | sideslip angle | rad |
| `p`, `q`, `r` | body angular rates | rad/s |
| `T` | thrust value from the dataset | dataset unit |
| `psi2`, `psi3` | auxiliary model states, published unchanged | dataset unit |
| `Fault_Flag` | fault state (`0` normal, `1` fault) | boolean |
| `DoS_Flag` | denial-of-service state (`0` normal, `1` attacked) | boolean |

The online controller uses `x`, `y`, `h`, the world velocity implied by
`V/chi/gamma`, and `T/psi2/psi3` as reference/feed-forward values. Gazebo is
never assigned a pose directly. The reference body orientation uses
`Rz(chi) * Ry(-gamma) * Rx(mu) * Rz(beta) * Ry(-alpha)`. The visible attitude
is PX4's physically achieved result, while the complete recorded attitude,
body rates, `T`, `psi2`, and `psi3` remain available in `/odom` and `/state`.

Initial positions are UAV1 `(0, -40, 50)`, UAV2 `(-12, 0, 50)`, UAV3
`(-24, 40, 50)`, and UAV4 `(-36, 80, 50)` metres. Before the first Excel
sample is published, each aircraft performs PX4 OFFBOARD vertical takeoff to
world `z=50 m` under the Standard VTOL motor and aerodynamic plugins.

Intervals use the half-open convention `[start, end)`. The final sample at
exactly 90 seconds has both flags cleared.
