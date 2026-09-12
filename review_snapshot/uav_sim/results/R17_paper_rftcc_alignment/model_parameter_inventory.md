# R17 model-parameter inventory

Status: **BLOCKED_EQ34_MODEL_PARAMETERS**

This inventory compares the model actually selected by the launch path with
Yang et al., Eqs. (1)--(15). It does not copy the paper's 25 kg example values
into the PX4 Standard VTOL.

## Runtime model authority

- `scripts/spawn_px4_vtol_sitl.py:173-224` selects the `standard` profile and
  loads `/home/lu/catkin_ws/src/models/models/standard_vtol_gimbal/vtol_N.sdf`.
- `config/vtol_dynamics_profiles.yaml:7-9` states that `standard` is the stock
  PX4 Standard VTOL and does not modify its SDF.
- The resolved UAV1 source is
  `/home/lu/catkin_ws/src/models/models/standard_vtol_gimbal/vtol_0.sdf`.
- The aerodynamic section matches PX4's source model at
  `/home/lu/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/standard_vtol/standard_vtol.sdf`.

## Parameter mapping

| Paper quantity | Runtime evidence | Status for Eqs. (13)--(15) |
|---|---|---|
| `m_i` | Base link mass is 5 kg; child rotor, surface and gimbal links have additional masses | PARTIAL: no validated reduction to the paper's single rigid-body mass |
| `s_i` | LiftDragPlugin areas are 0.50 m² per wing, 0.01 m² elevator and 0.02 m² rudder | MISSING UNIQUE MAPPING: these are plugin surface areas, not one validated paper wing area |
| `b_i` | No explicit aerodynamic wing-span parameter in the active SDF | MISSING |
| `c_i` | No explicit mean aerodynamic chord parameter in the active SDF | MISSING |
| air density | `1.2041 kg/m³` in each active LiftDragPlugin | AVAILABLE, but differs from the paper example |
| `C_D0,C_Dalpha,C_Dalpha2` | Active plugin exposes `a0`, `cla`, `cda` and stall slopes | MISSING: plugin lift/drag law is not the polynomial coefficient model in Eq. (5) |
| `C_Y0,C_Ybeta` | No matching lateral-force coefficient pair | MISSING |
| `C_L0,C_Lalpha` | `a0/cla` exist per surface, but no validated conversion to the paper's whole-aircraft lift coefficients | MISSING UNIQUE MAPPING |
| roll moment coefficients `C_l*` | Elevon lift coupling exists, but the full Eq. (7) coefficient set is absent | MISSING |
| pitch moment coefficients `C_m*` | Elevator lift coupling exists, but the full Eq. (7) coefficient set is absent | MISSING |
| yaw moment coefficients `C_n*` | Rudder surface lift exists, but the full Eq. (7) coefficient set is absent | MISSING |
| inertia / `c_i1..c_i9` | Link inertias exist in SDF, including articulated child links | PARTIAL: paper rigid-body constants are not validated for this articulated plugin model |

## State and derivative mapping

| Required quantity | Current source | Status |
|---|---|---|
| `x,y,h` | MAVROS `local_position/odom`, transformed to mission frame | AVAILABLE through an ENGINEERING-ADAPTER |
| `V` | norm of MAVROS local velocity | AVAILABLE as ground-speed-like, not validated airspeed |
| `chi,gamma` | derived from MAVROS local velocity | AVAILABLE through an ENGINEERING-ADAPTER |
| `mu` | attitude quaternion roll | AVAILABLE |
| `alpha` | `clamp(-pitch-gamma)` in controller | ESTIMATE ONLY; not a measured aerodynamic angle of attack |
| `beta` | no measured or estimated actual sideslip in the controller | MISSING |
| `p,q,r` | MAVROS IMU angular velocity | AVAILABLE |
| physical `T_i` | normalized attitude-target command is logged; no measured aerodynamic thrust | MISSING |
| neighbor `Xa_dot` | relay contains velocity, but Eq. (21)--(23) derivative semantics are not yet validated end-to-end | PARTIAL |
| neighbor `Xa_ddot` | no validated transmitted/virtual acceleration source | MISSING |
| `a_hat_dot` | directly produced by the Eq. (19) implementation | AVAILABLE |
| `a_hat_ddot` | no validated causal estimator/analytic implementation | MISSING |
| `F1_i,G1_i` | require the missing model coefficients and actual `alpha/beta/T` above | MISSING |

## Gate decision

`PAPER_OUTER_PX4_INNER` and `PAPER_FULL_RFTCC` remain disabled. Implementing
Eq. (34) now would require at least one forbidden substitution (`F1=0`,
`G1=I`, copied paper-airframe coefficients, zero neighbor acceleration, or
zero `a_hat_ddot`). R17 therefore proceeds only through
`PAPER_GRAPH_ONLY` diagnostics.
