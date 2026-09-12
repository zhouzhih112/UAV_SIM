# uav_sim

中文配置、MATLAB/PX4 动力学差异、Excel 闭环跟踪流程、论文实验口径以及供其他
开发者或智能体接管项目的关键文件索引见：
[`docs/UAV_SIM_AGENT_HANDOFF_REPORT_CN.md`](docs/UAV_SIM_AGENT_HANDOFF_REPORT_CN.md)。

## Paper experiment quick start

The publication workflow is separate from the manual GUI workflow. It uses
`config/paper_scenarios.yaml` as the single source of truth, physically takes
off to 50 m, transitions all four PX4 vehicles to fixed-wing mode, starts the
Excel clock only after that transition, injects faults/DoS online, and writes a
self-contained result directory.

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash

rosrun uav_sim validate_paper_experiment.py

roslaunch uav_sim paper_experiment.launch \
  scenario:=combined controller_mode:=2 seed:=1 \
  run_id:=combined_c2_seed001 gazebo_gui:=false

rosrun uav_sim paper_analyze.py \
  --run-dir ~/uav_sim_results/combined_c2_seed001
```

The supported scenario names are `nominal`, `dos_only`, `fault_only`, and
`combined`. Controller modes are `0=feedforward`, `1=cooperative`, and
`2=resilient`. The experiment is PX4 software-in-the-loop (SITL), not HITL.

ROS 1 Noetic PyQt5 GCS console and Gazebo Classic closed-loop simulation for
four fixed-wing VTOL aircraft.  The default workbook is the smooth reference
and event schedule in
`data/UAV_dataset_4uav_ros_vtol_combined.xlsx`.

## Run

```bash
cd ~/catkin_ws
catkin_make --pkg uav_sim
source devel/setup.bash
roslaunch uav_sim uav_gazebo_sim.launch
```

The workbook is imported automatically. The dark PyQt5 console follows the
same top-navigation, tab, grouped-panel, state-table, and system-terminal
layout as `catkin_gcs/scripts/view_task/view_task_planning.py`. Use the controls
in this order:

Gazebo's GUI client is started with a package-managed offline Fuel
configuration. All village and aircraft assets are resolved locally, so Fuel
network availability does not delay scene startup.

1. The GUI selects the same `village_recon.sdf` village map used by
   `view_task_planning.py`; click `① 生成固定翼 VTOL 场景`.
2. Click `② VTOL 垂直起飞至 50 m`. The backend starts four independent PX4
   SITL instances and four MAVROS namespaces (`/plane_0` through `/plane_3`).
   The GUI then streams local position setpoints, arms PX4, selects OFFBOARD,
   and lets the Standard VTOL motor/aerodynamic plugins climb physically to
   world `z=50 m`. It does not teleport the models during takeoff.
3. Select a controller mode and click `③ 执行 Excel 轨迹`.

Pressing the replay button starts the transition sequence first; it does not
start the Excel clock immediately. The controller accelerates along a straight
50 m altitude corridor and requests PX4's fixed-wing transition 2 m/s before
the Excel initial speed (12 m/s for the current 14 m/s workbook). The expected
speed gain during the 3 s open-loop transition brings the aircraft close to
the workbook's initial speed, and
uses PX4's documented airspeed-less transition mode with a 3 s open-loop
window. This makes four-instance SITL deterministic if one instance's
`airspeed_validated` publisher stalls; the transition request itself is still
gated by the actual MAVROS horizontal speed. As soon as all four vehicles
report fixed-wing state, their physical positions are mapped to the Excel
initial coordinates and the workbook starts at its native 200 Hz rate. There
is no artificial speed tolerance gate: residual initial speed error is a
physical initial-condition error handled and recorded by the closed-loop
controller. The online controller runs at
50 Hz, reads MAVROS position/velocity feedback, computes cooperative velocity
and attitude/thrust commands, and sends `mavros_msgs/AttitudeTarget` to PX4.
PX4 generates the motor and aerodynamic response and Gazebo integrates the
resulting motion. The backend never calls `/gazebo/set_model_state`.

## 起飞、转换与跟踪的指令衔接

“启动仿真”和“执行 Excel 跟踪”不是同一个控制阶段，但速度在交接处必须
连续：

| 阶段 | 指令源 | 速度/加速方式 |
|---|---|---|
| 垂直起飞 | `vtol_takeoff_controller.py` 位置指令 | 在首个 Excel `x/y` 上方物理爬升至 50 m，不读取 Excel 时间轴 |
| 前转换加速 | PX4 OFFBOARD 位置走廊 | 在约 12 m/s 请求转换，`MPC_XY_CRUISE=14.5 m/s`，`MPC_XY_VEL_MAX=18 m/s` |
| 状态接管 | PX4 状态与 MAVROS 反馈 | 四机均为固定翼时立即锁定物理位置与 Excel 初始坐标的映射并启动时间轴；不设速度容差门控 |
| 固定翼跟踪 | `resilient_trajectory_controller.py` 姿态/推力指令 | Excel 从 ULog 标定的 17.4 m/s 物理接管速度开始，用 8 s 的 C2 平滑段连接到约 20 m/s 周期巡航 |

Excel 的 `0-8 s` C2 段仍由真实 PX4/Gazebo 闭环执行并保存在原始日志中，但 GUI
曲线、样本数以及论文 RMSE/最大误差从 `t=8 s` 开始。这样不会把转换后的初始化
瞬态混入稳态指标，也不会删除可复查的原始数据。

MATLAB 参考中的迎角不是随意的姿态曲线。当前
`generate_UAV_dataset_4uav_ros_vtol_reference.m` 使用四机 PX4 ULog 标定的
`standard_vtol` 配平范围：交接时 `alpha=0.010 rad`，随后 C2 连接到
`0.010 rad` 的 ULog 校准值。高度闭环在 P/D 反馈之外还使用带限幅的积分项，专门消除
持续高度偏差；积分在每次任务开始时复位，最大只修正 `0.50 m/s` 垂直速度，避免
转换或故障期间积分饱和。

前转换阶段不额外发送 Excel 加速度指令；PX4 会根据位置走廊和速度限制
在内部产生所需加速度。在此期间同时启用另一套 `AttitudeTarget` 会形成两个控制器
争抢执行器，所以轨迹控制器保持抑制。

确认固定翼状态后，加速度前馈才启用。程序对 Excel `x/y/h` 做一阶、二阶
因果差分并低通滤：速度用于基础前馈，切向加速度用于推力前馈，法向加速度
用于协调转弯滚转前馈。因此“加速度指令”已经进入控制链，但不会作为与
PX4 争用的第二个独立控制模式。

水平位置反馈按参考速度方向分解为沿航迹和横航迹两轴。当前总等效位置增益分别为
`0.50` 和 `0.30`；沿航迹增益较高用于消除推力/速度环造成的相位距离，横航迹增益
保持较小并继续受滚转角、滚转速率限制，以避免固定翼左右摇摆。
这两个性能增强项只在本机参考消息新鲜且无本机执行器故障时启用；Leader DoS
导致参考冻结或故障生效时会自动退回基础容错协同反馈，防止追赶陈旧位置或在
执行器能力下降时放大位置指令。
此外，容错模式会用最后收到行的 `V/chi/gamma` 在 `prediction_limit` 内外推丢失的
虚拟 Leader 位置，使链路恢复时不会把数十米的位置跳变直接送入闭环；普通协同模式
仍采用 hold-last，作为论文中的非容错对照。

At the gated handoff, the controller freezes the first Excel reference and the
physical MAVROS poses from the same handoff event, then applies
`offset = excel_start - px4_local_handoff`. Consequently the reported mission
coordinate at time zero is exactly the first Excel coordinate. This is a frame
calibration, not a Gazebo pose assignment or teleport. The attitude conversion remains
`Rz(chi) * Ry(-gamma) * Rx(mu) * Rz(beta) * Ry(-alpha)`, with all workbook
angles in radians.

For closed-loop MAVROS commands, the workbook uses positive `mu` for an ENU
counter-clockwise (left) turn, while PX4 positive roll is right-wing-down.
The controller therefore applies `roll_px4 = -mu_applied` only at the final
attitude-command boundary; the MATLAB control/fault vector keeps its original
sign convention.

The workbook's aerospace body rates are converted from x-forward/y-right/z-down
to Gazebo x-forward/y-left/z-up before being written to odometry, so the
published angular velocity is `(p, -q, -r)`.

The three selectable comparison modes are:

- `仅前馈`: no position/formation feedback or fault compensation.
- `普通协同控制`: closed-loop formation control; a lost link holds the last
  neighbor packet and actuator faults are not compensated.
- `容错抗DoS控制`: predicts a stale neighbor with a constant-velocity model
  and pre-compensates a diagnosed actuator fault.

The online fault path uses the MATLAB generalized control vector
`u=[T, psi2, psi3]`.  The controller publishes nominal, pre-compensated, and
applied controls; the injected actuator applies
`u_applied = rho .* u_pre + ubar`.  The resilient mode currently assumes that
the fault has already been diagnosed and therefore knows `rho/ubar`; it is an
active fault-tolerant controller, not an unknown-fault estimator.

The `Communication_Links` sheet drives a real ROS link gate.  During a DoS
window the corresponding sender-to-receiver odometry topic stops publishing.
The ordinary and resilient modes then use hold-last and prediction,
respectively.  MAVROS OFFBOARD heartbeats are never dropped.

The curve tab plots dashed Excel references and solid MAVROS actual
`V/chi/h`, followed by tracking and formation errors. Orange spans are DoS
windows and red spans are actuator-fault windows.

Every GUI trajectory run also records the MAVROS/PX4 feedback automatically.
When replay ends it writes the combined workbook under
`~/uav_sim_results/gui_exports/gui_<timestamp>/gazebo_actual_states.xlsx`
plus one CSV per aircraft. The four workbook sheets use the same 18 columns
as the MATLAB reference. Position, velocity and attitude come from PX4
feedback; p/q/r come from MAVROS IMU; T/psi2/psi3 are the applied generalized
control channels. PX4 does not expose a direct sideslip estimate, so the
exported beta is currently zero.

The GUI launch is passive by default: it displays the configured workbook
path but does not read it or start Gazebo/PX4 automatically. Click **导入
Excel**, then **生成 VTOL 场景**, then perform takeoff and trajectory execution.
For an unattended workflow, pass `auto_load_excel:=true`; this only loads the
workbook and still does not start the physical backend by itself.

Camera-gimbal controller spawners are also disabled by default because they
are not used by the trajectory experiment. This prevents irrelevant waits for
`controller_manager/load_controller` during PX4/Gazebo startup. Enable them
only when camera pointing is needed with `load_gimbal_controllers:=true` on
`fixed_wing_backend.launch`.

The **实验结果** tab is updated online from PX4/Gazebo feedback. It displays
per-aircraft sample count, tracking RMSE/maximum error, signed height error and
height RMSE/maximum absolute error, formation RMSE/maximum error, fleet means,
minimum physical separation, and the currently active DoS and actuator-fault
events. Before takeoff, select one of the four paper
scenarios in the **论文实验场景** selector. The GUI reads the same
`config/paper_scenarios.yaml` used by the headless paper workflow, so changing
the selector changes both the colored event spans and the events injected into
ROS; it does not modify the Excel workbook.

For example, the default combined scenario can be opened explicitly with:

```bash
roslaunch uav_sim uav_excel_sim_gui.launch \
  paper_mode:=true scenario:=combined
```

The GUI result page is intended for live inspection and demonstrations. Use
`paper_experiment.launch` plus `paper_analyze.py` for archived publication
tables and plots.

The GUI and headless publication entry points use the same physical flight
backend. The GUI launches `fixed_wing_backend.launch` when the scene button is
pressed, while `paper_experiment.launch` includes that same file directly.
Therefore takeoff, transition thresholds, derivative feed-forward, PX4 model,
and controller gains are identical; only the orchestration and result archival
are different.

The GUI publishes the four reference streams on `/uav1` through `/uav4`. For
example, `/uav1/reference`, `/uav1/state`, `/uav1/fault_flag`, and
`/uav1/dos_flag` are available during replay. Controller evidence is exposed
on:

- `/uav1/actual_state`
- `/uav1/reference_kinematics`
- `/uav1/control/nominal`
- `/uav1/control/precompensated`
- `/uav1/control/applied`
- `/uav_sim/network/uav2_to_uav1/odom`

The three control-vector topics contain
`[ExcelTime, T, psi2, psi3]`. `actual_state` contains
`[Time,x,y,h,V,chi,gamma,mu,alpha,beta,tracking_error,formation_error,mode]`.
`reference_kinematics` contains the causally differentiated and smoothed
`[Time,vx,vy,vz,ax,ay,az,roll_rate,pitch_rate,yaw_rate,roll_accel,pitch_accel,yaw_accel]`.
Velocity and acceleration are used as command feed-forward terms; the topic
is also recorded so the generated command can be audited in a paper run.

To publish the same takeoff and workbook trajectory without the GUI/Gazebo
launcher:

```bash
roslaunch uav_sim publish_trajectories.launch
```

Gazebo model spawning follows the existing swarm launcher: it invokes
`models/spawn_uav.launch` for each aircraft, uses the generated
`models/models/standard_vtol_gimbal/vtol_0.sdf` through `vtol_3.sdf`, and
assigns MAVROS UDP ports `14540` through `14543` with PX4 remote ports
`14580` through `14583`.

All four Excel references start at 50 m. The takeoff phase reaches exactly
50 m first; pressing Start then begins the closed-loop reference sequence.

The `data` directory intentionally contains only the default closed-loop
workbook so the GUI cannot accidentally select a pre-disturbed response.

## Physical backend requirements

- `~/PX4-Autopilot/build/px4_sitl_default/bin/px4`
- the workspace `models` package and its generated `vtol_0.sdf`–`vtol_3.sdf`
- ROS Noetic `mavros`, `mavros_msgs`, `gazebo_ros`, and Gazebo Classic

The GUI owns only the processes it launches. It does not run the reference
script's global `killall` commands, so unrelated ROS/Gazebo sessions are not
terminated when the window closes.
