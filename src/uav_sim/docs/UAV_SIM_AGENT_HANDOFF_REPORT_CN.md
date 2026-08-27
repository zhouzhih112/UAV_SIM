# ROS–PX4 四机 VTOL Excel 轨迹仿真交接报告

生成日期：2026-08-18  
工作区：`/home/lu/catkin_ws`  
ROS 包：`/home/lu/catkin_ws/src/uav_sim`

## 1. 报告用途

本文供后续开发者或智能体快速接管项目，集中说明：

1. MATLAB 程序与 PX4/Gazebo 动力学的差异；
2. 当前有效 MATLAB、Excel 与旧文件之间的对应关系；
3. ROS 如何让真实 PX4/Gazebo 模型闭环跟踪 Excel 轨迹；
4. 起飞、前转换、坐标对齐、故障与 DoS 注入、统计和绘图的完整链路；
5. 已确认的问题、实验风险和下一步建议。

本工程是 **ROS 1 Noetic + PX4 SITL + MAVROS + Gazebo Classic** 四机软件在环仿真，
不是 HITL，也不是通过 Gazebo 接口直接修改模型位姿的动画回放。

## 2. 当前权威文件

### 2.1 最新 MATLAB 与工作簿

当前轨迹生成器：

```text
generate_UAV_dataset_4uav_ros_vtol_reference.m
```

当前默认工作簿：

```text
data/UAV_dataset_4uav_ros_vtol_combined.xlsx
```

该 MATLAB 是面向 PX4/Gazebo 闭环跟踪的**平滑参考生成器**。它不是旧论文简化
动力学方程的再次积分。工作簿包含 `UAV1`～`UAV4` 和
`Communication_Links` 工作表，每架无人机的状态列为：

```text
Time x y h V chi gamma mu alpha beta p q r T psi2 psi3 Fault_Flag DoS_Flag
```

当前参考的主要设计为：

- 四机初始世界高度均为 50 m；
- 固定翼接管速度参考从约 17.4 m/s 开始；
- 前 8 s 使用五阶 C2 平滑连接；
- 随后连接到约 20 m/s 的周期巡航参考；
- 位置、速度、航迹角和姿态在运动学上保持相容；
- Excel 是名义参考，攻击和故障在 ROS 中在线施加。

### 2.2 旧 MATLAB 和旧预览图

以下名称属于历史版本，不能作为当前 PX4/Gazebo 实测结果；这些旧 MATLAB 源文件
目前已不在包内，交接资料包只保留其问题分析，不再附带旧实现：

```text
generate_UAV_dataset_5nodes.m
generate_UAV_dataset_5nodes_original.m
generate_UAV_dataset_5nodes_original_init_guard.m
generate_UAV_dataset_5nodes_disturbed_simplified.m
data/UAV_dataset_4uav_ros_vtol_original_model_combined_preview.png
```

旧 PNG 直接绘制 MATLAB 内部积分状态 `data(i).X1`，没有读取 MAVROS/PX4 反馈。
它只能说明旧 MATLAB 模型的响应，不能用来评价当前 Gazebo 跟踪精度。

## 3. MATLAB 简化模型

旧模型使用状态：

\[
X_1=[x,y,h]^T,\quad X_2=[V,\chi,\gamma]^T,
\]

\[
Y_1=[\mu,\alpha,\beta]^T,\quad Y_2=[p,q,r]^T.
\]

位置运动学为：

\[
\dot x=V\cos\gamma\cos\chi,\qquad
\dot y=V\cos\gamma\sin\chi,\qquad
\dot h=V\sin\gamma.
\]

集中气动力模型为：

\[
\bar q=\tfrac12\rho V^2,
\]

\[
D=\bar qS(C_{D0}+C_{D\alpha}\alpha+C_{D\alpha2}\alpha^2),
\]

\[
L=\bar qS(C_{L0}+C_{L\alpha}\alpha),\qquad
Y=\bar qS(C_{Y0}+C_{Y\beta}\beta).
\]

主要旧参数为：

| 参数 | MATLAB 值 |
|---|---:|
| 质量 `m` | 25 kg |
| 翼面积 `S` | 0.5 m² |
| 翼展 `b` | 2.5 m |
| 平均弦长 `c` | 0.5 m |
| 空气密度 `rho` | 1.225 kg/m³ |
| 转动惯量 | `Ixx=100, Iyy=200, Izz=150, Ixz=10 kg·m²` |
| 积分步长 | 0.005 s，前向欧拉 |

旧模型还人为加入状态阻尼、导数限幅和速度限幅。这些项有助于数值稳定，但不是
标准六自由度刚体方程的一部分。

### 3.1 旧轨迹开头下坠的原因

旧模型初始条件包括：

```text
V0 = 20 m/s
alpha0 = 0.1 rad
gamma0 = [0, 0.05, -0.05, 0] rad
```

在 `m=25 kg` 时重力约为 245 N；按照旧脚本参数，初始升力约为 98 N。即使加入
脚本的 50 N 最低推力，垂直支撑仍显著小于重力，因此初始
`gamma_dot` 约为 `-0.195 rad/s`，轨迹必然先下降。UAV3 的初始
`gamma=-0.05 rad`，所以其下降最明显。

另一个结构性问题是旧脚本虽然计算：

```matlab
psi = [T; alpha_des*sin(mu_des); alpha_des*cos(mu_des)];
```

但 `psi2/psi3` 没有实际进入后续气动力或力矩方程；定义的舵面控制导数也没有形成
完整执行机构通道。因此控制器算出的期望攻角不能直接建立相应升力。这是旧曲线出现
明显下降、拉起和振荡的重要原因。

## 4. PX4/Gazebo 动力学

PX4/Gazebo 不积分 MATLAB 的 `[V,chi,gamma,mu,alpha,beta]` 简化状态方程，而是由
Gazebo 对完整刚体状态进行积分：

\[
\dot p_I=R_{IB}v_B,
\]

\[
m(\dot v_B+\omega_B\times v_B)
=F_{aero}+F_{prop}+R_{BI}F_g,
\]

\[
I\dot\omega_B+\omega_B\times(I\omega_B)
=M_{aero}+M_{prop}.
\]

其姿态由四元数积分，机翼、升降面和方向面通过 Gazebo 气动力插件分别在压力中心
施力，电机包含转速、时间常数、饱和和混控，PX4 内部还包含姿态环、速率环、位置环、
状态估计、模式切换和安全保护。

### 4.1 两种动力学的核心差异

| 项目 | MATLAB 旧简化模型 | PX4/Gazebo Standard VTOL |
|---|---|---|
| 状态 | 航迹变量和欧拉角的简化状态 | 位置、速度、四元数、机体系角速度 |
| 刚体自由度 | 集中简化方程 | 完整六自由度刚体 |
| 质量 | 25 kg | 标准模型约 5 kg 机体并含附属质量 |
| 惯量 | 数十至数百 kg·m² | 约 0.3～0.8 kg·m²量级 |
| 气动力 | 单一集中升阻力 | 多个气动面分布式插件 |
| 失速 | 基本未建模 | 气动插件包含失速分段 |
| 执行器 | 理想控制量 | 电机/舵面动态、饱和、混控 |
| 飞控 | 自定义理想控制律 | PX4 多层闭环与状态机 |
| 转换 | 没有真实 VTOL 构型切换 | 多旋翼、过渡、固定翼状态机 |
| 数值处理 | 欧拉积分和人工限幅 | Gazebo 物理求解器 |
| 反馈数据 | MATLAB 内部真值 | MAVROS 转发的 PX4 估计状态 |

因此两者不应逐点重合。论文中应把 MATLAB 视为参考模型与控制设计来源，把
PX4/Gazebo 视为存在参数摄动、执行器约束和未建模动态的高保真验证对象。

### 4.2 25 kg 参数试验结论

工程已加入可选择的动力学 profile：

```text
config/vtol_dynamics_profiles.yaml
src/uav_sim/vtol_dynamics_profile.py
```

曾尝试 `matlab_25kg_scaled` profile，但四机冒烟测试出现 PX4 速度、高度和滚转姿态
估计/预检告警，无法稳定完成垂直起飞，测试已安全终止。结论是：不能只把质量、惯量、
推力和气动力按比例整体放大。若要建立 25 kg 模型，必须联合完成：

1. 质量、质心和惯量重新辨识；
2. 各气动面面积、压力中心和升阻力系数重新建模；
3. 电机最大推力、转速响应和混控重新匹配；
4. 多旋翼起飞控制器重新整定；
5. 固定翼配平点和 TECS/姿态增益重新整定；
6. VTOL 前转换参数与安全条件重新验证。

正式论文实验目前应以标准 profile 为基线。

## 5. ROS 跟踪 Excel 的实现原理

### 5.1 总体数据流

```text
MATLAB 平滑参考
        │
        ▼
Excel UAV1～UAV4
        │
        ▼
ROS 实验/GUI 调度器
        │ 参考位置、速度、姿态、控制前馈、事件时钟
        ▼
resilient_trajectory_controller.py
        │ MAVROS AttitudeTarget
        ▼
PX4 SITL × 4
        │ 电机与舵面输出
        ▼
Gazebo Standard VTOL × 4
        │ 物理状态
        ▼
MAVROS 位置/速度/姿态反馈
        │
        ├── 闭环反馈
        ├── GUI 实际曲线
        └── CSV/rosbag/论文指标
```

控制器没有调用 `/gazebo/set_model_state`，所以模型不会逐行“闪现”到 Excel 坐标。
Excel 是期望值，飞机是否跟上取决于 PX4、Gazebo 动力学和闭环控制器。

### 5.2 起飞和固定翼接管阶段

完整阶段如下：

1. Gazebo 生成四架 Standard VTOL；
2. 启动四个独立 PX4 SITL 和 MAVROS namespace：`/plane_0`～`/plane_3`；
3. `vtol_takeoff_controller.py` 连续发送 OFFBOARD 位置设定值；
4. 四机以多旋翼模式物理爬升至世界高度 50 m；
5. 在 50 m 高度走廊中水平加速；
6. 达到转换请求条件后发送 VTOL 前转换请求；
7. 等待四架飞机均由 PX4 报告 `fixed_wing`；
8. 在同一交接事件冻结首个 Excel 样本和四机 MAVROS 物理位置；
9. 建立坐标映射并启动 Excel 时间轴；
10. 释放姿态/推力跟踪控制器。

前转换期间不应同时让位置控制器和 `AttitudeTarget` 控制器争抢执行器。因此固定翼
状态确认前，轨迹姿态/推力输出保持抑制。

### 5.3 坐标对齐

接管时对每架无人机计算：

```text
offset = excel_start_position - px4_local_handoff_position
mission_position = px4_local_position + offset
```

这样任务坐标在 Excel `t=0` 时与 Excel 首行完全一致，但 Gazebo 模型没有被移动。
这是坐标系标定，不是瞬移，也不应隐藏之后的真实动力学误差。

### 5.4 参考差分与前馈

控制器不仅逐点读取 `x/y/h`。它还对参考位置和姿态进行因果一阶、二阶差分，并进行
低通平滑，得到：

```text
vx vy vz
ax ay az
roll_rate pitch_rate yaw_rate
roll_accel pitch_accel yaw_accel
```

这些量通过 `/uavN/reference_kinematics` 发布，供论文审计。速度作为基础前馈，切向
加速度影响推力，法向加速度生成协调转弯滚转前馈；位置误差和编队误差则形成反馈项。
最终只由一个 `MAVROS AttitudeTarget` 链路向 PX4 输出，避免控制模式冲突。

### 5.5 坐标与符号约定

- Excel 的 `h` 为世界坐标向上高度；
- Excel 中角度单位均为 rad；
- 参考姿态组合采用
  `Rz(chi) * Ry(-gamma) * Rx(mu) * Rz(beta) * Ry(-alpha)`；
- Excel 正 `mu` 表示 ENU 左转倾侧，而 PX4 正滚转是右翼向下，因此最终命令边界使用
  `roll_px4=-mu_applied`；
- 航空机体系角速度写入 Gazebo/ROS 时采用 `(p,-q,-r)` 转换。

## 6. DoS 和执行器故障

### 6.1 DoS

DoS 通过阻断指定“发送端→接收端”的 ROS 状态链路实现，只阻断协同状态或 Leader
参考，不阻断 MAVROS OFFBOARD 心跳。否则 PX4 会退出 OFFBOARD，实验将混入飞控
失联保护，无法单独评价协同控制器。

当前九个时间区间采用半开区间 `[start,end)`：

```text
[10,17) UAV4 -> UAV1
[15,22) Leader -> UAV2
[20,28) UAV1 -> UAV3
[35,42) UAV2 -> UAV4
[40,48) UAV3 -> UAV1
[50,57) UAV4 -> UAV2
[65,71) Leader -> UAV3
[75,82) UAV1 -> UAV4
[80,86) UAV2 -> UAV3
```

正式论文运行以 `config/paper_scenarios.yaml` 为事件真值。

### 6.2 执行器故障

广义控制向量为：

```text
u = [T, psi2, psi3]
```

故障模型为：

```text
u_applied = rho .* u_pre + bias
```

容错模式对已诊断的 `rho/bias` 做前置补偿。该实现属于主动容错控制，不是未知故障
在线辨识器。程序应同时记录 nominal、precompensated 和 applied 三组控制量。

## 7. GUI、论文实验和指标

GUI 与无界面论文入口使用同一个物理后端 `launch/fixed_wing_backend.launch`。
GUI 用于调试和展示；正式论文数据应由：

```text
launch/paper_experiment.launch
scripts/paper_experiment.py
scripts/paper_analyze.py
```

生成和分析。

原始数据必须保留起飞、转换和平滑接管全过程。论文稳态指标可从 Excel `t=8 s` 后
计算，但必须明确说明排除了 0～8 s 的初始化平滑段，不能只删除误差较大的样本。

建议至少报告：

- 每架无人机跟踪 RMSE 和最大误差；
- 高度有符号误差、高度 RMSE 和最大绝对误差；
- 编队 RMSE 和最大误差；
- 最小实际机间距；
- DoS/故障区间内指标；
- 恢复阶段指标；
- 统计开始时间和有效样本数。

纵轴限制可以用于局部放大，但必须同时提供完整范围图，不能通过缩放坐标轴代替误差
改善。

## 8. 启动和验证

工作区同时包含 ROS 1 和 ROS 2 包，但 `uav_sim` 是 ROS 1 catkin 包。使用：

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make --pkg uav_sim
source devel/setup.bash
```

单机主机网络建议：

```bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_HOSTNAME=localhost
unset ROS_IP
```

GUI 启动：

```bash
roslaunch uav_sim uav_excel_sim_gui.launch \
  paper_mode:=true scenario:=combined
```

论文实验前校验：

```bash
rosrun uav_sim validate_paper_experiment.py
```

无界面论文运行示例：

```bash
roslaunch uav_sim paper_experiment.launch \
  scenario:=combined controller_mode:=2 seed:=1 \
  run_id:=combined_c2_seed001 gazebo_gui:=false
```

## 9. 已确认事实与待验证事项

### 已确认

- 当前默认 Excel 对应 `generate_UAV_dataset_4uav_ros_vtol_reference.m`；
- 旧 original-model PNG 不是 Gazebo 实测数据；
- 旧 MATLAB 初始状态不配平，开头下坠有明确力学原因；
- ROS 采用实际 PX4/Gazebo 闭环，不使用模型位姿瞬移；
- 固定翼接管时进行任务坐标标定；
- DoS 和故障在 ROS 控制链在线注入；
- 直接同比例放大到 25 kg 的 Gazebo profile 未通过稳定起飞测试。

### 待验证

- 标准 profile 下单机完整起飞—转换—90 s 跟踪的可重复性；
- 四机并行时每架 PX4 前转换成功率；
- 稳态段真实跟踪误差是否满足论文目标；
- 不同控制模式是否在相同场景和随机种子下形成可信对照；
- rosbag、CSV、GUI 和分析脚本的时间轴是否完全一致；
- 25 kg 高保真模型的独立建模和重新整定。

## 10. 后续接管建议

1. 首先只使用 standard dynamics profile 做单机测试；
2. 验证 50 m 起飞和前转换后再恢复四机；
3. 不要使用旧 PNG 判断当前性能；
4. 所有误差必须由 MAVROS/PX4 实际反馈计算；
5. 对齐 Excel、ROS 时间、PX4 时间戳和坐标系后再调整增益；
6. 先检查速度、攻角、升力余量和执行器饱和，再盲目增大位置增益；
7. 正式实验固定 Excel 校验和、YAML、控制器模式和随机种子；
8. 若继续开发 25 kg 模型，应先建立配平与参数辨识报告，再调整 PX4。

## 11. 关键代码入口

| 文件 | 作用 |
|---|---|
| `generate_UAV_dataset_4uav_ros_vtol_reference.m` | 最新 MATLAB 平滑参考生成器 |
| `data/UAV_dataset_4uav_ros_vtol_combined.xlsx` | 当前默认工作簿 |
| `data/README.md` | Excel 字段和生成来源说明 |
| `scripts/vtol_takeoff_controller.py` | 起飞、加速、前转换和接管 |
| `scripts/resilient_trajectory_controller.py` | Excel 闭环跟踪、差分前馈和容错控制 |
| `scripts/paper_experiment.py` | 正式实验调度和归档 |
| `scripts/uav_excel_sim_gui.py` | GUI 展示与手动流程 |
| `config/paper_scenarios.yaml` | 论文场景事件真值 |
| `config/vtol_dynamics_profiles.yaml` | Gazebo 动力学 profile |
| `launch/fixed_wing_backend.launch` | GUI 与论文入口共享物理后端 |
| `docs/UAV_SIM_AGENT_HANDOFF_REPORT_CN.md` | 动力学对比、ROS 跟踪流程和项目交接总报告 |

---

交接时最重要的边界是：**MATLAB/Excel 提供参考，PX4/Gazebo 产生实际响应，ROS
控制器负责连接二者。参考曲线、旧 MATLAB 内部响应和 PX4/Gazebo 实测曲线必须始终
分开标注。**
