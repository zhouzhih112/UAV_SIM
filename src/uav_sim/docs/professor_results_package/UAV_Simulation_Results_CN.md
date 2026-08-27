# 四架固定翼 VTOL 在 DoS 与执行器故障下的 PX4/Gazebo 仿真结果说明

## 摘要

本实验使用 ROS 1 Noetic、PX4 SITL、MAVROS 与 Gazebo Classic 构建四架固定翼垂直起降无人机的闭环编队仿真。无人机先以多旋翼模式垂直起飞至 50 m，再完成前转换并进入固定翼模式，随后跟踪 Excel 中给出的 90 s 参考轨迹。实验在线施加有向通信链路 DoS 和执行器失效/偏置故障，并使用容错抗 DoS 控制器产生 PX4 姿态与推力指令。

本文数值来自最新一次完整 Gazebo 导出，而不是 MATLAB 参考曲线。统计区间为 Excel 时间 8–90 s；0–8 s 的五阶平滑交接段仍参与控制，但不计入论文指标。最终四机平均三维跟踪 RMSE 为 **6.562 m**，平均高度 RMSE 为 **0.296 m**，平均编队 RMSE 为 **2.105 m**，最小实际机间距离为 **37.668 m**。

![最终 Gazebo/PX4 结果](final_gazebo_results.png)

图中虚线是 Excel 名义参考，实线是 PX4/Gazebo 实际状态；橙色背景为 DoS 时间窗，红色背景为持续执行器故障时间窗。

## 仿真设置与数据流程

系统由四个独立 PX4 SITL 实例、四套 MAVROS 命名空间、Gazebo 六自由度飞行器模型、ROS 轨迹控制器、DoS 链路仿真器和实际状态记录器组成。默认启动配置使用 PX4 Standard VTOL 模型（机身主质量约 5 kg）；工程也提供 25 kg 相似缩放模型，但最终导出的 Excel 本身不保存启动参数，因此正式归档时应同时保存 launch 参数或 rosparam 快照。

```text
Excel 参考轨迹（200 Hz 数据库）
        ↓ 当前实验时刻二分选点
ROS 参考与实验时钟（50 Hz）
        ↓
容错协同控制器（50 Hz）
        ↓ AttitudeTarget
MAVROS → PX4 SITL → Gazebo 六自由度模型
        ↓
实际状态与实际施加控制量 → CSV/XLSX
```

Excel 每架 UAV 的列为：

```text
Time x y h V chi gamma mu alpha beta p q r T psi2 psi3 Fault_Flag DoS_Flag
```

其中位置、速度、航向、航迹角和姿态是名义参考；`T, psi2, psi3` 是控制器前馈量；Flag 是事件标签。它们不是 Gazebo 已经实现的真实状态。

## Excel 参考轨迹的生成方法

参考数据库采用 0.005 s 采样间隔，共 18,001 点，时间范围 0–90 s。前 8 s 使用五阶 $C^2$ 平滑连接：

$$
s=\operatorname{sat}(t/8,0,1),\qquad B(s)=10s^3-15s^4+6s^5.
$$

当前参考文件中的速度、航向和高度为

$$
V_r=14+B(s)\left[17+\sin(2\pi t/30)-14\right],
$$

$$
\chi_r=B(s)\,0.16\sin(2\pi t/60),
\qquad
h_r=50+B(s)\,1.5\sin(2\pi t/45).
$$

由高度差分得到 $\dot h_r$，再计算水平速度与航迹倾角：

$$
V_{xy}=\sqrt{\max(V_r^2-\dot h_r^2,0)},\qquad
\gamma_r=\operatorname{atan2}(\dot h_r,V_{xy}).
$$

位置由速度积分得到：

$$
\dot x_r=V_{xy}\cos\chi_r,\qquad
\dot y_r=V_{xy}\sin\chi_r,
$$

$$
x_r=x_0+\int_0^t\dot x_r\,d\tau,\qquad
y_r=y_0+\int_0^t\dot y_r\,d\tau.
$$

四机初始偏移分别为 $(0,-40)$、$(-12,0)$、$(-24,40)$、$(-36,80)$ m，使用相同运动时序，因此形成固定名义编队。协调转弯滚转角及角速度通过一、二阶差分构造：

$$
\mu_r=\operatorname{atan2}(V_r\dot\chi_r,g),\quad
p=\dot\mu_r,\quad q=\frac{d(\gamma_r+\alpha_r)}{dt},\quad
r=\dot\chi_r\cos\gamma_r.
$$

名义广义控制量为

$$
T_r=28+2.5\sin(2\pi t/30),\qquad
\psi_{2r}=\alpha_r\sin\mu_r,\qquad
\psi_{3r}=\alpha_r\cos\mu_r.
$$

## DoS 与执行器故障

所有时间窗均为左闭右开 $[t_s,t_e)$。本次 combined 场景的 DoS 事件为：

| 编号 | 被切断的有向链路 | 时间/s |
|---|---|---:|
| DoS01 | UAV4 → UAV1 (`a41`) | [10, 17) |
| DoS02 | Leader → UAV2 (`a02`) | [15, 22) |
| DoS03 | UAV1 → UAV3 (`a13`) | [20, 28) |
| DoS04 | UAV2 → UAV4 (`a24`) | [35, 42) |
| DoS05 | UAV3 → UAV1 (`a31`) | [40, 48) |
| DoS06 | UAV4 → UAV2 (`a42`) | [50, 57) |
| DoS07 | Leader → UAV3 (`a03`) | [65, 71) |

DoS 不是只修改界面 Flag。链路关闭时，ROS 链路仿真器停止向指定接收机发布对应邻机里程计；Leader 链路关闭时，停止向 UAV2 或 UAV3 转发新的 Leader 参考。PX4 自身的 IMU、位姿反馈和 OFFBOARD 心跳不被切断，所以 DoS 通过“邻机/Leader 信息变旧”间接影响编队与轨迹控制，而不是直接关闭电机。实际导出的通信工作表也已核验：5 条受攻击的 UAV 间链路均同时出现 0 和 1；两条虚拟 Leader 链路不属于四机矩阵，由接收机 DoS 状态单独记录。

执行器故障模型为

$$
\mathbf u_f=\boldsymbol\rho\odot\mathbf u+\mathbf b,
\qquad \mathbf u=[T,\psi_2,\psi_3]^T.
$$

| UAV | 时间/s | $\rho=[\rho_T,\rho_{\psi2},\rho_{\psi3}]$ | $b=[b_T,b_{\psi2},b_{\psi3}]$ |
|---|---:|---|---|
| UAV1 | [30, 90) | [0.9, 0.7, 0.8] | [-0.15, -0.05, -0.25] |
| UAV2 | [45, 90) | [0.7, 0.9, 0.6] | [-0.35, -0.10, -0.25] |
| UAV3 | [55, 90) | [0.8, 0.9, 0.7] | [-0.30, -0.20, -0.15] |
| UAV4 | 无 | [1, 1, 1] | [0, 0, 0] |

## 控制器原理

控制器由参考前馈、单机位置/速度反馈、编队误差反馈、DoS 预测和已知故障逆补偿组成。对 UAV $i$，三维跟踪误差与编队误差定义为

$$
\mathbf e_{p,i}=\mathbf p_i-\mathbf p_{r,i},
$$

$$
\mathbf e_{f,i}=
\frac{\sum_{j\in\mathcal N_i}w_{ij}
\left[(\mathbf p_i-\mathbf p_j)-(\mathbf p_{r,i}-\mathbf p_{r,j})\right]}
{\sum_{j\in\mathcal N_i}w_{ij}}.
$$

协同速度指令的核心形式为

$$
\mathbf v_{c,i}=\mathbf v_{r,i}
-K_p(\mathbf e_{p,i}+K_f\mathbf e_{f,i})
-K_v(\mathbf v_i-\mathbf v_{r,i}).
$$

参考位置和姿态的一阶、二阶差分经过低通滤波后提供速度、加速度、角速度和角加速度前馈。速度指令再转换为航向、航迹角、协调转弯滚转和推力，最后作为 MAVROS `AttitudeTarget` 发送给 PX4 内环。

当邻机数据超过 0.15 s 未更新时，容错模式使用限长 5 s 的常速度预测：

$$
\hat{\mathbf p}_j(t)=\mathbf p_j(t_s)+\mathbf v_j(t_s)
\min(t-t_s,5),
$$

并让其可信权重逐渐衰减：

$$
w_{ij}=\exp[-0.12\max(t-t_s-0.15,0)].
$$

Leader 参考丢失时也使用最后收到的 $V,\chi,\gamma$ 作短时外推。对已知执行器故障，容错模式先计算

$$
\mathbf u_{pre}=(\mathbf u_n-\mathbf b)\oslash\boldsymbol\rho,
$$

再经过真实故障映射；若无饱和和模型误差，$\mathbf u_f\approx\mathbf u_n$。实际仿真中仍会因推力/姿态限幅、气动力学和 PX4 内环动态产生残余误差。

## 指标定义与最终结果

三维跟踪误差、跟踪 RMSE、高度 RMSE 和编队 RMSE 分别为

$$
e_{tr,i}(k)=\|\mathbf p_i(k)-\mathbf p_{r,i}(k)\|_2,
$$

$$
\operatorname{RMSE}_{tr,i}=
\sqrt{\frac{1}{N}\sum_{k=1}^N e_{tr,i}^2(k)},
$$

$$
\operatorname{RMSE}_{h,i}=
\sqrt{\frac{1}{N}\sum_{k=1}^N[h_i(k)-h_{r,i}(k)]^2},
$$

$$
\operatorname{RMSE}_{f,i}=
\sqrt{\frac{1}{N}\sum_{k=1}^N\|\mathbf e_{f,i}(k)\|_2^2}.
$$

统计使用 8–90 s，每机 4,118 个记录样本：

| UAV | 跟踪 RMSE/m | 最大跟踪误差/m | 高度 RMSE/m | 最大高度偏差/m | 编队 RMSE/m | 最大编队误差/m |
|---|---:|---:|---:|---:|---:|---:|
| UAV1 | 7.333 | 14.339 | 0.304 | 0.495 | 1.895 | 3.295 |
| UAV2 | 7.747 | 13.723 | 0.297 | 0.601 | 2.356 | 6.059 |
| UAV3 | 6.363 | 14.298 | 0.303 | 0.511 | 1.638 | 4.142 |
| UAV4 | 4.807 | 10.081 | 0.280 | 0.469 | 2.532 | 4.486 |
| **四机均值** | **6.562** | — | **0.296** | — | **2.105** | — |

补充统计中，UAV1–UAV4 的速度 RMSE 分别为 0.177、0.463、0.220、0.198 m/s；航向角 RMSE 分别为 0.714°、1.091°、1.023°、0.706°。最小实际机间距离为 37.668 m。

这些结果说明：四机完成了 90 s 物理闭环轨迹且没有发生机间碰撞；高度与航向跟踪较好；三维跟踪误差主要来自水平面内、尤其是沿航迹方向的累积偏差。UAV2 的速度和航向误差最大，且其最大编队误差达到 6.059 m，这与其遭受 Leader DoS、邻机链路 DoS 和持续执行器故障的组合时间序列相符，但单次 combined 实验不能单独证明每个事件的因果贡献。

如需在论文中证明容错控制器优于普通控制器，必须在相同 Excel、初始条件和事件表下至少比较 `nominal`、`dos_only`、`fault_only`、`combined` 场景，并分别运行普通协同控制与容错控制。当前结果只证明该控制器在本次 combined 场景下的闭环表现，不能代替成组对照实验和重复试验统计。

## MATLAB 参考数据与 Gazebo 实际数据的区别

MATLAB/Excel 数据是运动学参考和故障/攻击计划：位置由指定的 $V,\chi,\gamma$ 积分得到，姿态和广义控制量由解析关系与差分得到，因此曲线可以非常平滑。它不包含 PX4 状态估计、气动力、惯性、电机/舵机动态、饱和、时延和离散控制误差。

Gazebo 导出则是闭环物理响应：PX4 内环、电机与气动力插件、六自由度刚体方程、ROS 控制器、DoS 丢包和执行器故障共同决定实际曲线。因此 Gazebo 数据不应被称为“MATLAB 轨迹的复制”，而应称为“对 MATLAB/Excel 参考的物理闭环跟踪结果”。

本材料包包含：

- `UAV_reference_trajectory.xlsx`：用于仿真的名义参考与通信矩阵；
- `Gazebo_actual_results.xlsx`：最终一次 PX4/Gazebo 实际结果；
- `final_metrics.csv/json`：从实际导出重新计算的指标；
- `final_gazebo_results.png`：可直接用于结果说明的英文图；
- `UAV_Simulation_Results_EN.md`：可发给外国教授的英文版。
