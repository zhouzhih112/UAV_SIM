# UAV 仿真数据生成全过程说明

本文说明 `uav_sim` 中两类数据的来源：

1. 作为 PX4/Gazebo 闭环输入的 Excel 参考数据；
2. PX4/Gazebo 实际飞行后导出的 Excel 和 CSV 数据。

二者不能混用。参考 Excel 是期望轨迹和事件标签，Gazebo 导出是物理模型、PX4、
MAVROS 和 ROS 控制器共同作用后的实际响应。

## 1. 数据链路总览

```text
MATLAB/Python 轨迹生成器
        │
        ▼
参考工作簿（UAV1～UAV4 + Communication_Links）
        │  200 Hz 数据库，dt=0.005 s
        ▼
GUI 独立 rospy.Timer
        │  50 Hz，按当前实验时刻二分选取一个参考点
        ├── /uav_sim/sim_time
        ├── /uavN/reference
        ├── /uavN/state 或受 Leader 链路门控的 state_raw
        ├── /uavN/fault_flag
        └── /uavN/dos_flag
        │
        ▼
容错协同轨迹控制器（50 Hz）
        │
        ├── 一阶/二阶差分和低通滤波
        ├── 编队、位置、速度和姿态/推力控制
        ├── DoS 链路门控及故障注入/补偿
        └── MAVROS AttitudeTarget
        │
        ▼
PX4 SITL + Gazebo 六自由度物理模型
        │
        ├── MAVROS 位姿、速度、IMU
        ├── /uavN/actual_state
        └── /uavN/control/applied
        │
        ▼
GazeboActualRecorder
        ├── 每架 UAV 一个实时 CSV
        └── 结束时合并为 gazebo_actual_states.xlsx
```

## 2. 当前默认参考工作簿

当前 GUI 和后端默认读取：

```text
data/UAV_dataset_4uav_ros_vtol_combined.xlsx
```

该文件的 SHA-256 为：

```text
7d350df532c4a97ef4226c39e5d6ba3578d423c50509b091e353e50822ef5c47
```

实测结构如下：

| 项目 | 当前值 |
|---|---:|
| UAV 工作表 | `UAV1`、`UAV2`、`UAV3`、`UAV4` |
| 通信工作表 | `Communication_Links` |
| 每架 UAV 样本数 | 18,001 |
| 时间范围 | 0～90 s |
| 采样间隔 | 0.005 s |
| 数据库采样率 | 200 Hz |
| 初始速度 | 14 m/s |
| 速度范围 | 14～18 m/s |
| 高度范围 | 48.5～51.5 m |

四架飞机初始位置为：

```text
UAV1 = (  0, -40, 50) m
UAV2 = (-12,   0, 50) m
UAV3 = (-24,  40, 50) m
UAV4 = (-36,  80, 50) m
```

四机使用相同的速度、航向和高度时序，只叠加固定的水平编队偏移，因此名义编队
几何不会因为各机参考速度不同而持续发散。

每个 UAV 工作表必须严格包含以下 18 列：

```text
Time x y h V chi gamma mu alpha beta p q r T psi2 psi3 Fault_Flag DoS_Flag
```

## 3. 当前参考轨迹的数学生成方法

时间序列为

$$
t_k=k\Delta t,\qquad \Delta t=0.005\ \mathrm{s},\qquad k=0,\ldots,18000.
$$

前 8 s 使用五阶 C2 平滑连接函数：

$$
s=\operatorname{sat}\left(\frac{t}{8},0,1\right),
\qquad B(s)=10s^3-15s^4+6s^5.
$$

它在两端满足一阶、二阶导数为零，可以避免固定翼交接时参考速度和加速度突然跳变。

根据当前 Excel 数值逐点反算并验证，当前文件实际采用：

$$
V_p(t)=17+\sin\left(\frac{2\pi t}{30}\right),
$$

$$
\chi_p(t)=0.16\sin\left(\frac{2\pi t}{60}\right),
$$

$$
h_p(t)=50+1.5\sin\left(\frac{2\pi t}{45}\right).
$$

平滑后的参考为

$$
V_r(t)=14+B(s)\left[V_p(t)-14\right],
$$

$$
\chi_r(t)=B(s)\chi_p(t),
$$

$$
h_r(t)=50+B(s)\left[h_p(t)-50\right].
$$

由高度一阶差分得到垂直速度，再计算水平速度和航迹倾角：

$$
\dot h_r\approx\operatorname{gradient}(h_r,\Delta t),
$$

$$
V_{xy}=\sqrt{\max(V_r^2-\dot h_r^2,0)},
\qquad
\gamma_r=\operatorname{atan2}(\dot h_r,V_{xy}).
$$

水平位置不是单独随意生成，而是由速度积分得到：

$$
\dot x_r=V_{xy}\cos\chi_r,
\qquad
\dot y_r=V_{xy}\sin\chi_r,
$$

$$
x_r(t)=x_0+\int_0^t\dot x_r(\tau)d\tau,
\qquad
y_r(t)=y_0+\int_0^t\dot y_r(\tau)d\tau.
$$

程序采用梯形积分 `cumtrapz`。协调转弯滚转角为

$$
\mu_r=\operatorname{atan2}(V_r\dot\chi_r,g).
$$

当前 Excel 中迎角恒为

$$
\alpha_r=0.010\ \mathrm{rad},
$$

侧滑角使用带不同相位的微小周期信号，并在前 8 s 通过 $B(s)$ 接入。角速度由一阶
差分得到：

$$
p=\frac{d\mu_r}{dt},\qquad
q=\frac{d(\gamma_r+\alpha_r)}{dt},\qquad
r=\dot\chi_r\cos\gamma_r.
$$

名义广义控制量为

$$
T=28+2.5\sin\left(\frac{2\pi t}{30}\right),
$$

$$
\psi_2=\alpha_r\sin\mu_r,
\qquad
\psi_3=\alpha_r\cos\mu_r.
$$

这些量是控制器的参考和前馈量，不是 Gazebo 已经实现的实际推力或姿态。

## 4. Excel 中的故障与 DoS 标签

所有区间采用左闭右开形式 $[t_s,t_e)$。

当前默认 Excel 的 `Fault_Flag` 为：

| UAV | 故障区间/s |
|---|---|
| UAV1 | `[30,34)` |
| UAV2 | `[45,49)` |
| UAV3 | `[60,64)` |
| UAV4 | `[75,79)` |

当前默认 Excel 的接收端 `DoS_Flag` 为：

| UAV | DoS 区间/s |
|---|---|
| UAV1 | `[10,17)`、`[40,48)` |
| UAV2 | `[15,22)`、`[50,57)` |
| UAV3 | `[20,28)`、`[65,71)` |
| UAV4 | `[35,42)` |

`Communication_Links` 使用 `1=通信正常`、`0=链路中断`。当前基础拓扑中启用的链路
是 `a12、a13、a24、a31、a34、a41、a42`，其中以下链路在攻击窗口被置零：

```text
a41: [10,17)    a13: [20,28)    a24: [35,42)
a31: [40,48)    a42: [50,57)
```

虚拟 Leader 到 UAV2/UAV3 的 `a02`、`a03` 不属于四机通信矩阵，由 ROS 中独立的
Leader 链路门控实现。

这些 Flag 和链路值不会预先修改 `x/y/h/V/chi` 等名义参考。故障衰减、偏置和 DoS
丢包是在 ROS 闭环运行时在线施加的，因此攻击区间内参考曲线仍然可以保持平滑。

### paper_mode 的覆盖关系

GUI 默认使用 `paper_mode=true`。此时运行事件以 `config/paper_scenarios.yaml` 为准，
Excel 中的 Flag 只保留为数据标签。当前 combined 场景包含 7 个 DoS 事件；执行器
故障则是 UAV1 从 30 s、UAV2 从 45 s、UAV3 从 55 s 持续到实验结束，UAV4 保持健康。

因此分析结果时必须保存场景 YAML，不能只查看 Excel 的 `Fault_Flag`。

## 5. 参考 Excel 如何进入 ROS/PX4

工作簿加载器会检查：

- 四个 UAV sheet 是否齐全；
- 表头是否与 18 列定义完全一致；
- 所有数据是否为有限数值；
- `Time` 是否严格递增；
- 四机是否使用完全相同的时间样本；
- Flag 和通信矩阵是否只能为 0 或 1。

固定翼转换完成后，GUI 用独立的 `rospy.Timer` 以 50 Hz 推进实验时间。Excel 仍是
200 Hz 数据库，但每个控制周期只通过二分查找选取当前时刻之前最近的一行：

$$
k=\max\{j\mid t_j\le t_{sim}\}.
$$

不会补发中间遗漏的全部 200 Hz 行，因此 GUI 绘图不会阻塞控制参考发布。

参考姿态从飞行力学角转换为 Gazebo/ROS FLU 姿态：

$$
R=R_z(\chi)R_y(-\gamma)R_x(\mu)R_z(\beta)R_y(-\alpha).
$$

机体系速度为

$$
\mathbf v_B=
\begin{bmatrix}
V\cos\alpha\cos\beta\\
-V\sin\beta\\
-V\sin\alpha\cos\beta
\end{bmatrix},
$$

航空 FRD 角速度转换到 Gazebo FLU 后为

$$
\boldsymbol\omega_{FLU}=(p,-q,-r).
$$

## 6. 控制器如何生成实际飞行状态

控制器以 50 Hz 接收参考和 MAVROS 实际位姿/速度。对位置和姿态做因果一阶、二阶
差分：

$$
\mathbf v_r(k)=\frac{\mathbf p_r(k)-\mathbf p_r(k-1)}{\Delta t},
$$

$$
\mathbf a_r(k)=\frac{\mathbf v_r(k)-\mathbf v_r(k-1)}{\Delta t}.
$$

原始差分再通过一阶低通：

$$
\hat x_k=\hat x_{k-1}+\left(1-e^{-\Delta t/\tau}\right)
(x_k-\hat x_{k-1}).
$$

过滤后的速度、加速度、角速度和角加速度进入位置/编队反馈、推力前馈、协调转弯
滚转前馈及姿态预瞄。控制器最终向 PX4 发布 `AttitudeTarget`，PX4 内环驱动电机和
舵面，Gazebo 再积分六自由度刚体、气动力和电机响应。

控制器发布的 `actual_state` 含 13 项：

```text
Time x y h V chi gamma actual_roll alpha beta tracking_error
formation_error controller_mode
```

这里的位置已使用固定翼交接时的任务坐标偏移：

$$
\Delta\mathbf p_i=\mathbf p_{Excel,i}(0)-\mathbf p_{PX4,i}(t_h),
\qquad
\mathbf p_{mission,i}=\mathbf p_{PX4,i}+\Delta\mathbf p_i.
$$

这是坐标标定，不是调用 Gazebo 接口瞬移模型。

## 7. Gazebo 实际数据如何导出

`gazebo_actual_recorder` 默认由后端启动。它订阅：

- `/uavN/actual_state`：实际位置、速度、航向、航迹角及误差；
- `/uavN/control/applied`：实际施加的 $[T,\psi_2,\psi_3]$；
- `/plane_N/mavros/imu/data`：机体系角速度；
- `/uavN/fault_flag`、`/uavN/dos_flag`：在线事件状态；
- `/uav_sim/link_status`：四机通信矩阵；
- `/uav_sim/replay_active`：开始和结束记录的开关。

当 `replay_active` 从 false 变为 true 时，新建：

```text
~/uav_sim_results/gui_exports/gui_<年月日_时分秒_微秒>/
```

飞行过程中立即写入：

```text
uav1_gazebo_actual.csv
uav2_gazebo_actual.csv
uav3_gazebo_actual.csv
uav4_gazebo_actual.csv
```

当 replay 结束或 ROS 节点关闭时，再合并生成：

```text
gazebo_actual_states.xlsx
```

Gazebo 导出的 18 列与参考 Excel 同名，但含义是实际响应：

| 导出列 | 实际来源 |
|---|---|
| `Time` | 连续实验时间 `/uav_sim/sim_time` |
| `x,y,h` | MAVROS 实际位置经任务坐标偏移后的值 |
| `V,chi,gamma` | MAVROS 实际速度计算结果 |
| `mu` | `-actual_roll`，转换回 MATLAB 左转为正的约定 |
| `alpha` | 实际姿态/速度估算迎角 |
| `beta` | 当前固定为 0，PX4 未直接提供侧滑估计 |
| `p,q,r` | IMU 角速度，按 `(x,-y,-z)` 转回航空符号 |
| `T,psi2,psi3` | `/uavN/control/applied` |
| `Fault_Flag,DoS_Flag` | 在线 ROS 事件话题 |
| 通信 sheet | 每次 UAV1 实际状态到达时保存的链路矩阵 |

## 8. 当前文件之间的版本差异

当前默认 Excel 是 `14～18 m/s` 版本，但现存 MATLAB 和 Python 平滑参考生成器已经
改为：

```text
handoff_speed = 17.4 m/s
periodic_speed = 20.0 + 1.2*sin(2*pi*t/30)
```

因此现在重新运行现存生成器，会覆盖出约 `17.4～21.2 m/s` 的新工作簿，不能逐字节
复现当前 SHA-256 为 `7d350d...` 的默认 Excel。现存 fixed-formation MATLAB 还比
当前 Excel 多定义了 `[75,82)` 和 `[80,86)` 两个 DoS 窗口。

两份现存平滑生成器之间也有细节差别：data 目录中的 fixed-formation MATLAB 强制
四机 `T` 完全相同，而 Python 生成器仍为不同 UAV 增加 `0.4*(uav-1)`；其通信 sheet
的基础拓扑也不等于当前默认 Excel 的稀疏基础拓扑。因此二者目前也不是逐字节等价
的双语言实现。

其余两个工作簿属于历史对照，不是 GUI 默认输入：

| 历史工作簿 | 初速度 | 主要特点 |
|---|---:|---|
| `UAV_dataset_4uav_ros_vtol_original_based.xlsx` | 20 m/s | 各机速度最高约 27～36 m/s，位置/高度时序不同 |
| `UAV_dataset_4uav_ros_vtol_original_based_v14.xlsx` | 14 m/s | 降速版本，但四机仍使用不同航向、高度和速度范围 |

论文定稿前必须选择并冻结一个权威版本：

1. 保留当前 `14～18 m/s` Excel，并把生成器参数恢复到与它完全一致；或
2. 采用现存 `17.4 m/s` 生成器重新生成 Excel，并重新完成全部 PX4/Gazebo 对照实验。

不能把当前 Excel 和现存 17.4 m/s 生成器描述为完全相同的数据版本。

## 9. 最新 Gazebo 导出及使用注意事项

当前检查到的最新导出为：

```text
~/uav_sim_results/gui_exports/gui_20260822_220244_473512/
```

每架 UAV 有 4,521 行，时间覆盖 0～90 s，正时间步中位数为 0.02 s，即约 50 Hz。
其中各有 21 个重复时间戳，这是两个同为 50 Hz、但相位未同步的 ROS Timer 在起止
边界或调度交错时产生的重复采样。实际数据仍可用于统计和绘图，但若要重新作为严格
递增的参考输入，必须先按 `Time` 去重；原始 CSV 应始终保留。

## 10. 生成与运行命令

现存 MATLAB fixed-formation 生成器会直接覆盖默认 Excel：

```matlab
run('~/catkin_ws/src/uav_sim/data/UAV_dataset_4uav_ros_vtol_combined_fixed_formation.m')
```

Python 无 MATLAB 生成方式为：

```bash
source ~/catkin_ws/devel/setup.bash
rosrun uav_sim generate_fixed_wing_demo.py \
  --profile smooth-reference \
  --output /tmp/UAV_dataset_4uav_ros_vtol_candidate.xlsx
```

建议先输出到 `/tmp` 对比，不要未经核对直接覆盖默认工作簿。

启动 GUI 仿真：

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch uav_sim uav_excel_sim_gui.launch
```

进入轨迹执行阶段后可检查实时频率：

```bash
rostopic hz /uav_sim/sim_time
rostopic hz /uav1/reference
rostopic hz /uav1/actual_state
```

三者应接近 50 Hz；参考 Excel 的 200 Hz 表示数据库分辨率，不要求 ROS 每一行都被
逐条发布。
