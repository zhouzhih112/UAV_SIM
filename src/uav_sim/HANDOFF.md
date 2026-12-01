# UAV_SIM 交接报告（2026-12-01 更新）

## 1. 项目目标

ROS 1 Noetic + Gazebo Classic + PX4 SITL + MAVROS 仿真 **4 架固定翼 VTOL**，垂直起飞至 50 m、前转换后跟踪 Excel 参考轨迹（`x, y, h, V, chi, gamma, mu, alpha, beta, ...`），并在 DoS + 执行器故障场景下验证容错编队控制。

控制链路：

```text
paper_experiment.launch
  -> fixed_wing_backend.launch (Gazebo + 4x PX4/MAVROS)
       -> resilient_trajectory_controller.py  (主机权威，SHADOW 模式)
  -> hil_host_bridge / dos_link_emulator (50 Hz 原子状态帧)
       -> 4x NVIDIA 板: resilient_board_controller.py
            -> resilient_trajectory_controller.py
                 -> uav_sim_hil/* (数字孪生、LSTM 残差、固定时间、通道反解)
```

默认工作簿：`data/UAV_dataset_4uav_ros_vtol_combined.xlsx`（不入 git，本地保留）。
批处理入口：`scripts/paper_experiment.py` / `paper_experiment.launch`。

## 2. 当前最重要的结论

### 2.1 编队误差诊断与 DT ACTIVE 修复进展

**SHADOW 链路正常**：带板 HIL SHADOW（run `atomic_sync_shadow_turn30_20261201_04`）编队 RMSE 仅 **0.066~0.088 m**，原子帧稳定 50 Hz，初始交接正常。

**DT ACTIVE 发散的三层根因（逐一定位并修复）**：

| 层 | run | 编队 RMSE (UAV1~4) | 根因 |
|---|---|---|---|
| 1 | `atomic_sync_active_turn30_20261201_01` | 10.6 / 60.3 / 88.8 / 33.6 m | b_nom=1 未标定，psi2 饱和 53~66% |
| 2 | `dt_active_calibrated_turn30_20261201_01` / `..._psi2only_02` | 345~452 m | T 通道 b=0.04 反解放大 25 倍；ACTIVE 未加载 tangent_speed/速度包络 → Vd 冲到 41~107 m/s |
| 3 | `dt_active_envelope_turn30_20261201_07` | 335~398 m | psi3=alpha·cos(mu) 被 gamma 反解推成负值（80% 时间）→ atan2(psi2,psi3) 跳象限 → roll 反号 → 航向正反馈到 ±2 rad |

**第 3 层已修复并实飞验证**（commit `8d6422f`）：`dt_controller_core.py` 新增 `min_effective_psi3`（ACTIVE 配置 0.01 = 参考 trim alpha），通道反解后截断 psi3 为正。带板 run `dt_active_signfix_turn30_20261201_08`：

- 编队 RMSE **28.6 / 49.8 / 59.8 / 84.8 m**（较修复前改善 5~13 倍）
- 航向误差从 ±2 rad 降到 **-0.06~+0.08 rad**；psi3 负值比例 80% → 0%
- 离线：单步 chi=+2.1 rad 输出 roll=+25.8°（正确右滚）；12 s 闭环 ±2.1 → 0.015 rad 收敛

**仍未解决**：t=0~2 s 有一次 -0.43 rad 的横向瞬态过冲（y 掉约 30 m 后缓慢拉回但位置无法恢复）。控制权切换连续性专项分析见 `docs/HANDOVER_ANALYSIS_20261201.md`：切换是硬门控；逐帧实测 UAV1/2 roll 从 0.000 跳到 +0.450、yaw 跳 -0.481（**此前 AUDIT_REPORT 的"-0.350→+0.450"数值有误，已修正**）。实测 y 误差在 t=2s 按左右翼对称分化，与 roll 符号对应；但 UAV4 无跳变却偏差最大，说明阶跃不是唯一因果。实际姿态响应经 PX4 内环滤波为渐变。DT 首帧 desired_chi≈-0.487（参考 0）的内部根因尚未定位，是当前最高优先诊断项。

**符号机制修正（重要）**：此前"psi3 变负导致 atan2 跳象限翻转 bank 符号"的表述不准确。`signed-alpha`（`resilient_control.py:134-156`）是无损等效向量表示（重构误差 ~1e-18），atan2 本身不翻符号。真实机制是 psi3<0 使 bank 落入 `|bank|>90°` 表示域，经 `applied_bank=clamp(±0.45)` 后 roll 符号与期望转向相反。psi3 限正令 alpha>0、bank 回到第一/四象限。**不得重复翻转 roll 符号，不得删除 signed-alpha 分支。**

**符号/单位排查结论**：`guidance_bank_to_px4_roll` 取反正确；单位全程 rad（b_nom[1]=50.5 量纲 1/s）；`chi=atan2(vy,vx)` ENU 定义正确；`replay_control[1]` 与 u_cmd[1] 同为有效通道量纲——四者均无问题。

**已应用的三项修复**：

1. `position_to_x2_mode` 改为 `tangent_speed`，速度包络 `[14, 22]`、`max_along_speed_correction=2.0`；`dt_controller_core.py` 对所有模式下发 speed_bounds/along 参数。**注意**：`position_to_x2.py:97-105` 中包络只在 tangent_speed 分支生效，vector_norm 分支忽略 speed_bounds；且 ACTIVE 的 speed_bounds 在 `resilient_trajectory_controller.py:1107` 被 ROS `~minimum_speed/~maximum_speed` 覆盖（默认上限 27）。详见审查报告 B 节。
2. 通道反解限幅改为固定 `channel_limits=(3.0, 0.35, 0.35)`，替代原来 `0.5*max(1,|feedforward|)`（推力通道上限从 ~13.5 降到 3.0）；未标定推力通道自适应增益保持 0。
3. 邻居 DT 仅在确有 `neighbor_x2dot` 时覆盖 `received_rate`，否则传 `None` 让 `BoundedLinkDigitalTwin` 自主差分，避免把转弯邻居当成静止。

离线复现验证：大误差输入 `desired_x2dot=-4.0` 时推力修正被限制在 -3.0（旧规则可达 -13.5），`desired_x2` 被夹到 14.0 下限。

**测试状态（离线审计 2026-12-01）**：HIL 库 31 passed / 1 skipped；`test_resilient_control.py` 12 passed；`test_hil_atomic_frame.py` 3 passed；新增 `test/test_active_channel_semantics.py` 8 passed。`test` 目录 discover 有 7 个 `_FailedTest`（缺被精简移除的分析脚本依赖，非断言失败）。环境 `/usr/bin/python3` 3.8.10、无 pytest、用 unittest。

**实飞验证**：第 1/2/3 层修复分别由 run07、run08 带板验证；psi3 符号修复（run08）确认有效。**完整可审计证据、参数生效矩阵、run04/07/08 对比、MATLAB/Python 模型一致性见 `docs/AUDIT_REPORT_20261201.md`。**

### 2.2 通道标定结果（离线）

`scripts/calibrate_dt_channels.py` 移植了 `dt_based_diamond_5agents.m` 第 10 节的 `dX2 = a + b*U` 回归：

- **psi2**：b ≈ 50，R² = 0.95~0.96，可靠 → 已写入 `config/dt_active_channel_calibration.yaml`
- **psi3**：b ≈ 0.30，R² = 0.16~0.17，跨 run 不一致 → 保持占位值 1.0
- **T**：b ≈ 0.04，R² ≈ 0.48 → 不要接入（反解除以 b 会放大修正约 25 倍导致推力暴走）

注意：标定文件里 `a_nom` 全置零。回归截距是绝对工作点偏置（T 通道约 -0.83），而反解把它当增量补偿用，直接用会加约 20 单位推力。

## 3. 安全闸门（已加）

`resilient_trajectory_controller.py` 新增：

- `~matlab_dt_channel_calibration_file` 参数，加载标定的 `a_nom/b_nom`
- **ACTIVE + temporary_python 且无标定文件 → 直接抛错拒绝启动**，避免再用 b_nom=1 起飞

`remote_board_manager.py` / `hil_board.launch` 已透传 `--matlab-dt-channel-calibration-file`。

## 4. 环境与已知坑

1. **NVIDIA GLX 损坏**：`nvidia-smi` 连不上驱动，Gazebo/图形程序会卡在 GLX 初始化。启动 Gazebo 必须加：
   ```bash
   export __GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe
   ```
   建议有空修复 NVIDIA 驱动。
2. **Python 环境抢占**：WorkBuddy 自带 Python 3.13 会抢占 PATH，导致 ROS 脚本缺 `yaml`。运行 roslaunch 前用：
   ```bash
   PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin bash -c '...'
   ```
3. **板端参数一致性**：`hil_board.launch` 默认 `speed_actuation_mode=refined_identified`，与主机 `legacy_linear` 不一致会导致板端启动即退出，必须显式传 `--speed-actuation-mode legacy_linear`。
4. **四块板**：192.168.1.103~106（用户 nvidia），SSH 密码需现场输入。`remote_board_manager.py <ip> check|start|stop|log` 管理。
5. **CLI 安装代理**：Google Antigravity CLI 官方脚本依赖 release manifest 域名，代理指向 `127.0.0.1:7897` 时连不上，切到可用代理后正常。

## 5. 复现命令

带板 SHADOW 验证（安全）：

```bash
# 主机（后台）
roslaunch uav_sim paper_experiment.launch scenario:=nominal controller_mode:=2 seed:=1 \
  run_id:=<new_run> excel_path:=<turn90 workbook> run_duration:=30.0 \
  hil_execution_mode:=hil4_shadow r11c_state_source_mode:=SOURCE_SIDE_FIXED \
  r11c_source_feedback_rate:=80.0 gazebo_gui:=false

# 四板（另开终端）
for ip in 192.168.1.103 192.168.1.104 192.168.1.105 192.168.1.106; do
  python3 scripts/remote_board_manager.py $ip start --speed-actuation-mode legacy_linear
done
```

结果在 `/home/lu/uav_sim_results/<run_id>/summary.yaml`，含编队/跟踪 RMSE 与全量 CSV/bag。

## 6. GitHub 仓库

https://github.com/zhouzhih112/UAV_SIM

- 只保留运行核心代码（128 文件）：`src/uav_sim/{src,config,launch,test,worlds}` + 24 个核心脚本 + 包元数据
- 本地备份 tag：`backup-before-slim`（原始 2172 文件）、`backup-slim-226`（中间版）可恢复被删的分析脚本与文档
- 大体积数据/结果/图表不入 git，保留在本地 `data/` 与 `/home/lu/uav_sim_results/`

## 7. 待办

1. 源码级排查 DT ACTIVE 的速度闭环（`desired_Vdot` / `c_along` / 推力上限）
2. 对 psi3 通道做专门小幅激励辨识（R² 目前太低）
3. 修复本机 NVIDIA 驱动或长期切软件渲染
4. 如需要被删的分析脚本/文档，从 tag 恢复后再选择性上传
