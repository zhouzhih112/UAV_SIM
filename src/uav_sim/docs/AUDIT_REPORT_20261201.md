# UAV_SIM DT ACTIVE 源码审查与可审计基线报告（2026-12-01）

基线：`main` @ `a10ab72e20dd03975548bcb8e516f595902ff5d0`，本地与远端一致。
上一修复：`8d6422f17e08f7900298fe9cb19f2c305c2bcf87`。
本次工作全程离线，未启动板端、未部署控制器、未进行实际飞行。

## A. 源码审查报告（文件 / 函数 / 行号 / 问题性质）

### A.1 语义分层（任务书 4.1，已确认风险）

| 层 | 位置 | 语义 |
|---|---|---|
| `u_nom` | `dt_controller_core.py:548-563` | 通道反解输出 = Excel 前馈 + 限幅修正；**psi3 下限施加在此层** |
| `u_cmd` | `dt_controller_core.py:571-574` | `u_nom` 经 `(nominal-bias)/lam` 逆补偿；对外暴露为 `u_eff_cmd` |
| `nominal` | `resilient_trajectory_controller.py:3161-3167` | ACTIVE 取 `dt_speed_result["u_eff_cmd"]` |
| `precompensated` | `:3182-3235` | nominal 经已知故障逆补偿（nominal 场景 = nominal） |
| `applied` | `:3236-3246` | precompensated 经 `apply_actuator_fault` 注入实际故障 |

**风险**：psi3 正下限在 `u_nom`，若 `lam<1` 或 `bias≠0`，`u_cmd[2]` 可能再次变负，绕过下限。当前 `temporary_python` 下 `lam=1, bias=0`（`Gamma` 硬编码 0，`lambda_bounds` 使 lam 保持 1），故本批实验不受影响。**不得无条件截断 applied 输出掩盖故障模型。**

### A.2 speed_bounds 覆盖（任务书 4.2，已确认）

- `resilient_trajectory_controller.py:1107`：`parameters.speed_bounds = (self.minimum_speed, self.maximum_speed)`。
- L695-696：默认值 `(14.0, 27.0)`，launch/config 未显式设置 `~minimum_speed/~maximum_speed`。
- 因此 ACTIVE calibration YAML 的 `fixed_wing_speed_bounds: [14.0, 22.0]` **在加载后被覆盖为 (14,27)**。
- 运行态 `uav_sim_rosparams.yaml` 仅有 `thrust_identification/safety/{min,max}imum_speed=14/22`（监视用），非控制器私有参数。
- run08 `Vd` 实测范围 14~16.32，未触及上限，**数值上无法区分上限 22/27**。
- 性质：**配置脆弱性**（换 launch 参数会静默偏离 YAML），本批实验无数值错误。

### A.3 增益白名单（任务书 4.3，已确认）

- ACTIVE 加载白名单 `:1066-1069` 仅含 `a_nom, b_nom, position_to_x2_mode, fixed_wing_speed_bounds, max_along_speed_correction, min_effective_psi3`，**不含 `kp_low/kp_high/kx2_low/kx2_high`**。
- 增益来源：`:988-995` 只从 ROS `~kx2_low_v/~kx2_high_v` 覆盖速度分量 [0]；横向 [1] 与航迹角 [2] 不可外部配置，走 `ControllerParameters` 默认 `(0.8,0.8,0.8)/(0.15,0.15,0.15)`。
- run04/run07/run08 rosparams 中无 kx2/kp 参数 → 实际用默认值。
- **结论**：改 YAML 不会改变增益；此前"调 kx2 横向分量"的建议需先增加配置入口与日志。

### A.4 vector_norm 包络（任务书 4.4，已确认文档错误）

- `position_to_x2.py:97-105`：`speed_bounds` 只在 `else`（tangent_speed）分支生效；`vector_norm` 分支 `:97-98` 用 `_norm(v_full)`，**不受 speed_bounds 约束**。
- `dt_controller_core.py:493-499` 对所有模式下发参数，但函数在 vector_norm 下忽略 → HANDOFF 旧表述"所有模式都下发、不允许绕过"不准确，已在本次更新修正。

### A.5 MATLAB 参数状态（任务书 4.5，已确认）

- `temporary_python()`（`dt_controller_core.py:255-280`）硬编码零 LSTM 权重、`Gamma_lambda=Gamma_bias=(0,0,0)`、`calibration_valid=True`。
- 不能称"完整 MATLAB DT-LSTM 参数移植"或"自适应容错已验证"。所有 DT ACTIVE 结果只能表述为临时参数下的工程验证。

### A.6 signed-alpha 机制修正（任务书 §3）

经离线验证 `effective_lateral_to_alpha_bank`（`resilient_control.py:134-156`）：
输入 `(-0.038,-0.013)` → `alpha=-0.0402, bank=+71.1°`，重构 `(alpha·sin(bank), alpha·cos(bank))=(-0.038,-0.013)`，误差 ~1e-18。

**修正此前错误表述**：`atan2` 不会因 psi3 变负而直接翻转角度符号；signed-alpha 是无损等效向量表示。真正机制是：psi3<0 使等效 bank 落到 `|bank|>90°` 的表示域，经 `applied_bank=clamp(bank, ±0.45)` 限幅后，roll 符号与期望转向相反，形成航向正反馈。psi3 限正修复使 alpha>0、bank 回到第一/四象限，从而符号正确。**保留现有符号约定，不重复翻转 roll，不删除 signed-alpha 分支。**

## B. 参数生效矩阵

| 参数 | 声明来源 | 声明值 | 实际生效 | 覆盖关系 / 证据 |
|---|---|---|---|---|
| `position_to_x2_mode` | ACTIVE YAML + 闸门 | tangent_speed | tangent_speed | 白名单透传；闸门拒绝非 tangent（L1077-1082） |
| `fixed_wing_speed_bounds` | ACTIVE YAML | [14,22] | **(14,27)** | L1107 被 ROS 默认值覆盖；Vd 14~16.32 未暴露差异 |
| `max_along_speed_correction` | ACTIVE YAML | 2.0 | 2.0 | 白名单透传；vector_norm 分支下会被函数忽略 |
| `min_effective_psi3` | ACTIVE YAML / Core 默认 | 0.01 / 0.001 | 0.01 | 白名单透传；run08 u_cmd psi3 mean=0.010 neg=0% |
| `kp/kx2` | Core 默认 + ROS `_v` | (0.15,...)/(0.8,...) | 默认值 | 不在白名单；rosparams 无对应项 |
| `Gamma_lambda/bias` | temporary_python 硬编码 | (0,0,0) | (0,0,0) | YAML 改动不影响 ACTIVE |

## C. run04 / run07 / run08 对比报告

数据口径：三个 run 的 `Time` 均自 0 起、50 Hz（dt=0.02）、评估起点 `evaluation_start_time_s=8.0`；`excel_row0_sha256` 与 `px4_git_commit` 三者一致。actual 样本数 1224/1183/1417。文件完整性：各 82~88 文件齐全（summary/manifest/scenario/bag/rosparams/五类 CSV）。

| 项目 | run04 SHADOW | run07 ACTIVE 修复前 | run08 ACTIVE 修复后 |
|---|---|---|---|
| `uav_sim_git_commit` | 4b7c4e4 | 20ef54a | 8d6422f |
| 编队 RMSE (UAV1~4, m) | 0.066/0.088/0.076/0.071 | ~335~398 | 59.8/49.8/28.6/84.8 |
| 绝对跟踪 RMSE (UAV1, m) | ~5.7 | ~472 | 52.5 |
| 高度平均偏差 (m) | — | — | +9.08 |
| 航向误差 (rad) | 正常 | ±2 发散 | -0.06~+0.08 |
| `u_cmd.psi3` 负值比例 | — | ~80% | 0% |

**关键区分**：
- SHADOW 的 0.07 m 是**原控制器接管**的结果，DT 仅并行计算，**不是 DT ACTIVE 闭环精度**。
- run08 剩余误差主要为**瞬态**：bag `t=122.172s` 控制权切换是硬门控（pretrack 立即停发）。逐帧实测：UAV1/2 roll 从 `0.000` 跳到 `+0.450`、yaw 从 `-0.006` 跳到 `-0.487/-0.370`；UAV3 roll 到 `-0.450`；UAV4 无跳变。切换前 pretrack 已把 roll 从早前转换阶段的 -0.350 拉回 0，**此前"从 -0.350 跳到 +0.450"的表述有误，已按 `docs/HANDOVER_ANALYSIS_20261201.md` 修正**。实际姿态响应是渐变的（内环滤波），yaw 指令跳变未直接体现为飞机航向跳变。稳态段（t>8s）编队误差基本平稳不再增长。
- **不得仅凭 y 偏移认定横向控制律异常**：证据指向模式切换 bumpless transfer 缺失，而非增益或符号。

## D. 离线复现与回归测试报告

环境：`/usr/bin/python3` 3.8.10；无 pytest，使用 `unittest`；`PYTHONPATH=src:.`。

| 测试 | 命令 | 结果 |
|---|---|---|
| HIL 库全套 | `python3 -m unittest discover -s src/uav_sim_hil/tests -p 'test_*.py'` | 31 passed, 1 skipped |
| `test_resilient_control.py` | 文件级运行 | 12 passed |
| `test_hil_atomic_frame.py` | 文件级运行 | 3 passed |
| 新增 `test_active_channel_semantics.py` | 文件级运行 | 8 passed |
| `test` 目录 discover | — | 137 run, 7 errors（均为 `_FailedTest` 模块导入失败，缺被精简移除的 `phase316_id_analyze` 等分析脚本，**非断言失败**） |

新增回归测试覆盖：signed-alpha 无损重构、roll 符号不重复翻转、配置透传、temporary_python 与 MATLAB 源区分、非有限值输入缺口（锁定"输入不校验、仅 step 输出校验"的真实行为）、nominal/compensated/applied 分层、SHADOW 不接管语义。未修改任何既有测试的物理含义。

离线复现：run08 实测状态单步回放显示 t=0.5~3s `desired_chidot>0`、`psi2_nom>0`、`bank>0`、`roll<0`（符号链自洽），与实测 chi 下降的差异由 bag 控制权切换瞬间的满舵阶跃解释。

## E. MATLAB / Python 模型一致性报告

| 项 | 状态 | 说明 |
|---|---|---|
| 固定时间位置层 `vref_xyz` | 已确认一致 | `MATLAB:559-560` ↔ `fixed_time.py:38-46`，公式逐项相同 |
| 固定时间 X2 层 `ft_x2` | 已确认一致（符号等价） | `MATLAB:575,580` 的 `-ft_x2` ↔ Python 函数内负号 |
| `sigpow` / `wrapToPi` / link weight | 已确认一致 | `fixed_time.py` 直接移植 |
| 速度映射 `chid` | **工程偏离** | MATLAB `atan2(vref)` 无包络；Python tangent_speed 加 [14,22] 包络 + along 限幅 |
| 通道模型 `dX2=a+bU` | **工程近似** | MATLAB 绝对模型；Python `a_nom=0` + Excel feedforward 的增量反解，**不是绝对截距辨识** |
| `b_nom` 标定 | 部分 | 仅 psi2（R²≈0.95）可靠；T=1.0、psi3=1.0 仍为占位值 |
| LSTM / 自适应 | **未验证** | temporary_python 零权重、Gamma=0；无 MATLAB 导出参数 |
| PX4 内环 | 未建模 | 模型为有效通道层，不等同舵面/电机动力学 |

**不得声称固定时间收敛证明已适用于完整 PX4 闭环。**

## F. 真实状态与工作边界

1. psi3 符号问题已修复并实飞验证（run08），但**编队 RMSE 仍 28~85 m**，远差于 SHADOW 原控制器 0.07 m。
2. 剩余主因是控制权切换瞬间的满舵阶跃（bumpless transfer 缺失），不是符号或增益。
3. 已发现的真实缺口：speed_bounds 覆盖、增益不可配置、输入参数无非有限校验、文档表述不准。本次只记录，未擅自改动控制器设计。
4. 未验证项：真实 MATLAB DT-LSTM 参数、T/psi3 通道辨识、自适应容错、固定翼闭环收敛证明。
5. 后续变更必须先补充配置入口与运行态日志，再在离线回放中确认，最后经授权才能上板。
