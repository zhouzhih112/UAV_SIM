# MATLAB 与 PX4/Gazebo 动力学及 Excel 轨迹跟踪说明

> 公式采用标准 Markdown 数学定界符：行内公式使用单美元符号，独立公式使用
> 双美元符号。在支持 MathJax/KaTeX 的 Markdown 预览器中可直接渲染。

## 1. MATLAB 与 PX4/Gazebo 动力学

这里必须区分两个概念：旧 MATLAB 程序通过简化气动力方程积分得到飞行状态，属于
“简化被控对象”；当前 MATLAB 程序只负责生成运动学连续的 Excel 期望轨迹，不再
模拟真实飞机受力。因而动力学对比的双方是“旧 MATLAB 简化被控对象”和
“25 kg PX4/Gazebo 六自由度被控对象”，Excel 位于两者之外，作为 ROS 控制器的
参考输入。

MATLAB 简化模型的状态定义为

$$
X_1=[x,y,h]^T,\quad X_2=[V,\chi,\gamma]^T,
$$

$$
Y_1=[\mu,\alpha,\beta]^T,\quad Y_2=[p,q,r]^T,
$$

其中，$V$ 为速度，$\chi$ 为航向角，$\gamma$ 为航迹倾角，$\mu$ 为滚转角，
$\alpha$ 为攻角，$\beta$ 为侧滑角。位置运动学为

$$
\dot x=V\cos\gamma\cos\chi,\qquad
\dot y=V\cos\gamma\sin\chi,\qquad
\dot h=V\sin\gamma.
$$

气动力采用集中参数模型：

$$
\bar q=\frac12\rho V^2,
$$

$$
D=\bar qS(C_{D0}+C_{D\alpha}\alpha+C_{D\alpha2}\alpha^2),
$$

$$
L=\bar qS(C_{L0}+C_{L\alpha}\alpha),\qquad
Y=\bar qS(C_{Y0}+C_{Y\beta}\beta).
$$

速度、航向角和航迹倾角动力学为

$$
\dot V=\frac{-D+T\cos\alpha\cos\beta}{m}-g\sin\gamma,
$$

$$
\dot\chi=
\frac{L\sin\mu+Y\cos\mu}{mV\cos\gamma}
-\frac{T\cos\alpha\sin\beta\cos\beta}{mV\cos\gamma}
+\frac{T\sin\alpha\sin\mu}{mV\cos\gamma},
$$

$$
\dot\gamma=
\frac{L\cos\mu-Y\sin\mu}{mV}
+\frac{T\cos\alpha\sin\beta\sin\mu}{mV}
+\frac{T\cos\alpha\cos\mu}{mV}
-\frac{g\cos\gamma}{V}.
$$

转动动力学写成

$$
\dot p=(c_1r+c_2p)q+c_3L_m+c_4N_m,
$$

$$
\dot q=c_5pr-c_6(p^2-r^2)+c_7M_m,
$$

$$
\dot r=(c_8p-c_2r)q+c_4L_m+c_9N_m.
$$

该模型质量为 25 kg，但采用理想化集中气动力、人工阻尼、状态限幅和固定步长积分。
旧模型还存在控制向量 $[T,\psi_2,\psi_3]$ 未完整进入气动力和力矩方程的问题，
因此 MATLAB 内部响应不能直接当作真实执行器响应。

PX4/Gazebo 使用完整六自由度刚体模型：

$$
\dot{\mathbf p}_I=R_{IB}\mathbf v_B,
$$

$$
m(\dot{\mathbf v}_B+\boldsymbol\omega_B\times\mathbf v_B)
=\mathbf F_{aero}+\mathbf F_{motor}+R_{BI}\mathbf F_g,
$$

$$
I\dot{\boldsymbol\omega}_B+
\boldsymbol\omega_B\times(I\boldsymbol\omega_B)
=\mathbf M_{aero}+\mathbf M_{motor}.
$$

每一个机翼或舵面根据自己的局部气流计算

$$
\bar q_i=\frac12\rho\|\mathbf V_{a,i}\|^2,\qquad
F_{L,i}=\bar q_iS_iC_{L,i}(\alpha_i,\delta_i),
$$

$$
F_{D,i}=\bar q_iS_iC_{D,i}(\alpha_i),\qquad
\mathbf M_i=\mathbf r_{cp,i}\times\mathbf F_i.
$$

所以左右机翼、升降面和方向面产生的力与力矩会分别进入刚体方程，并包含攻角、
舵偏和失速影响。电机近似满足

$$
\dot\omega_i=
\frac{\omega_{cmd,i}-\omega_i}{\tau_{up/down}},\qquad
T_i=k_T\omega_i^2,
$$

同时存在最大转速、饱和和混控。PX4 还包含状态估计、姿态环、角速度环、位置环以及
VTOL 模式转换状态机。

当前 25 kg 模型不是简单把质量单独改为 25 kg，而是采用相似缩放：

$$
m'=5m,\qquad I'=5I,\qquad S'=5S,\qquad k_T'=5k_T.
$$

因此重量、机翼面积和电机能力同时增加，近似保持翼载荷与推重比。当前主要惯量为

$$
I_{xx}=2.3885,\quad I_{yy}=1.7083,\quad I_{zz}=4.0552
\quad\mathrm{kg\,m^2}.
$$

它是“25 kg 等效 PX4 被控对象”，并不等于直接使用 MATLAB 中
$I_{xx}=100,I_{yy}=200,I_{zz}=150$ 的抽象惯量。后者与现有机体尺寸和 PX4 增益
严重不匹配，会导致起飞、姿态估计和模式转换不稳定。

| 对比项 | MATLAB 简化模型 | 25 kg PX4/Gazebo 模型 |
|---|---|---|
| 状态方程 | 航迹变量简化方程 | 完整六自由度刚体方程 |
| 气动力 | 集中升阻力 | 多气动面分布式作用力 |
| 执行器 | 理想控制输入 | 电机、舵面动态与饱和 |
| 姿态 | 欧拉角近似 | 四元数积分与 PX4 闭环 |
| VTOL 转换 | 未真实建模 | PX4 多旋翼/过渡/固定翼状态机 |
| 参数 | 论文理想参数 | 相似缩放后的可飞行参数 |
| 输出 | MATLAB 内部状态 | PX4 估计状态与 Gazebo 物理响应 |
| 与 Excel 的关系 | 可用于理论参考 | 接收 ROS 控制后产生实际响应 |

因此，MATLAB 用于生成参考和描述控制思想，PX4/Gazebo 用于验证控制器面对模型失配、
执行器限制和模式转换时的实际性能，两者不应要求逐点完全一致。

## 2. Excel 参考轨迹

为了避免固定翼转换完成后突然接入周期轨迹，前 8 s 使用五阶平滑函数

$$
B(s)=10s^3-15s^4+6s^5,\qquad
s=\mathrm{sat}\left(\frac{t}{8},0,1\right).
$$

该函数在两端满足 $B'(s)=B''(s)=0$，所以位置、速度和加速度可以平滑连接。
速度、航向和高度参考分别为

$$
V_r=V_0+B(s)(V_p-V_0),
$$

$$
\chi_r=B(s)\chi_p,qquad
h_r=50+B(s)(h_p-50),
$$

其中固定翼交接速度取 $V_0=17.4\ \mathrm{m/s}$。根据高度导数计算

$$
V_{xy}=\sqrt{V_r^2-\dot h_r^2},qquad
\gamma_r=\operatorname{atan2}(\dot h_r,V_{xy}).
$$

再由

$$
\dot x_r=V_{xy}\cos\chi_r,qquad
\dot y_r=V_{xy}\sin\chi_r
$$

积分得到 $x_r,y_r$，保证位置和速度在运动学上相容。协调转弯滚转角为

$$
\mu_r=\operatorname{atan2}(V_r\dot\chi_r,g).
$$

Excel 记录的是期望状态和前馈量，不是 Gazebo 实际飞行结果；DoS 和执行器故障也不
预先写入轨迹，而是在 ROS 控制过程中在线施加。

## 3. ROS 闭环跟踪算法

无人机先以多旋翼模式物理起飞到 50 m，然后水平加速并请求前转换。只有四架飞机均
报告固定翼状态后，才启动 Excel 时间轴。交接时计算任务坐标偏移

$$
\Delta\mathbf p_i=\mathbf p_{r,i}(0)-\mathbf p_{i}^{PX4}(t_h),
$$

$$
\mathbf p_i=\mathbf p_i^{PX4}+\Delta\mathbf p_i.
$$

这只是把 PX4 本地坐标映射到 Excel 任务坐标，不会修改 Gazebo 模型位置。

对 Excel 位置做一阶和二阶因果差分：

$$
\mathbf v_k^{raw}=\frac{\mathbf p_k-\mathbf p_{k-1}}{\Delta t},
\qquad
\mathbf a_k^{raw}=\frac{\mathbf v_k^{raw}-\mathbf v_{k-1}^{raw}}{\Delta t}.
$$

差分结果采用一阶低通滤波：

$$
\lambda=1-e^{-\Delta t/\tau},qquad
\mathbf y_k=\mathbf y_{k-1}+\lambda(\mathbf x_k-\mathbf y_{k-1}).
$$

加速度预瞄速度为

$$
\mathbf v_g=\mathbf v_r+\tau_a\operatorname{sat}(\mathbf a_r,a_{max}).
$$

定义位置误差和编队误差

$$
\mathbf e_{p,i}=\mathbf p_i-\mathbf p_{r,i},
$$

$$
\mathbf e_{f,i}=\frac{1}{\sum_j a_{ij}}
\sum_j a_{ij}\left[(\mathbf p_i-\mathbf p_j)
-(\mathbf p_{r,i}-\mathbf p_{r,j})\right].
$$

闭环速度指令为

$$
\mathbf v_{c,i}=\mathbf v_g
-K_p(\mathbf e_{p,i}+K_f\mathbf e_{f,i})
-K_v(\mathbf v_i-\mathbf v_r)
-K_I\int e_{h,i}\,dt\,\mathbf e_z.
$$

随后计算速度、航向和航迹倾角指令：

$$
V_c=\|\mathbf v_c\|,qquad
\chi_c=\operatorname{atan2}(v_{c,y},v_{c,x}),
$$

$$
\gamma_c=\operatorname{atan2}
\left(v_{c,z},\sqrt{v_{c,x}^2+v_{c,y}^2}\right).
$$

推力前馈与速度反馈为

$$
T_n=\operatorname{sat}\left[
T_r+k_V(V_c-V)+k_a a_{\parallel}
\right],
$$

其中

$$
a_{\parallel}=\frac{\mathbf v_r^T\mathbf a_r}{\|\mathbf v_r\|}.
$$

法向加速度产生协调转弯滚转前馈

$$
\dot\chi_a=\frac{v_xa_y-v_ya_x}{v_x^2+v_y^2},
\qquad
\mu_a=\operatorname{atan2}(V_{xy}\dot\chi_a,g).
$$

最终滚转和攻角指令为

$$
\mu_n=\operatorname{sat}
\left[(1-\eta)\mu_r+\eta\mu_a+k_\chi(\chi_c-\chi)\right],
$$

$$
\alpha_n=\operatorname{sat}
\left[\alpha_r+k_\gamma(\gamma_c-\gamma)\right].
$$

控制器构造广义控制向量

$$
\mathbf u_n=
\begin{bmatrix}
T_n\\
\alpha_n\sin\mu_n\\
\alpha_n\cos\mu_n
\end{bmatrix}.
$$

若执行器故障模型为

$$
\mathbf u_a=\boldsymbol\rho\odot\mathbf u_{pre}+\mathbf b,
$$

则已知故障下的容错预补偿为

$$
\mathbf u_{pre}=(\mathbf u_n-\mathbf b)\oslash\boldsymbol\rho,
$$

理想情况下可使 $\mathbf u_a\approx\mathbf u_n$。DoS 发生时，普通控制器保持最后
一次邻机状态；容错控制器采用有限时域常速度预测

$$
\hat{\mathbf p}_j(t)=\mathbf p_j(t_k)
+\mathbf v_j(t_k)\min(t-t_k,T_{pred}).
$$

最后将 $\mathbf u_a$ 还原为推力、滚转和攻角，组成姿态四元数及归一化推力发送给
PX4。PX4 内部姿态环和角速度环驱动电机与舵面，Gazebo 积分真实动力学，MAVROS 返回
实际位置、速度和姿态，形成完整闭环。整个过程不使用模型位姿瞬移。

## 4. 结论

该仿真的基本关系是：**MATLAB/Excel 给出平滑参考，ROS 计算前馈、协同反馈和容错
补偿，PX4 完成底层飞控，Gazebo 产生 25 kg 等效飞行器的物理响应。**

MATLAB 与 PX4/Gazebo 的质量可以统一到 25 kg，但状态方程、惯量、气动力分布、
执行器动态和控制层级仍然不同。因此合理目标不是让两条曲线数学上完全相同，而是让
PX4/Gazebo 的实际误差在可接受范围内收敛，并通过相同攻击、故障和实验条件比较不同
控制算法的跟踪性能与鲁棒性。
