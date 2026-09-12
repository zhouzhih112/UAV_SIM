# R8 端到端时间一致性审计报告

## 1. 结论

**分类 A：端到端时间不一致是 R7 周期性编队误差的主要根因。**

在控制增益、Excel、编队拓扑、PX4 参数以及 DoS/Fault/LSTM 开关均不变的条件下，R8 仅修复状态与参考的时间语义后：

- 8–90 s 四机平均编队 RMSE 降低 **31.93%**；
- 30–40 s 最大误差峰值降低 **33.48%**；
- 编队误差一阶差分 RMS（毛刺/粗糙度指标）降低 **21.45%**；
- 90 s 正式日志完整，四机各 4500 点，无 abort。

因此可以明确回答：**是，R7 约 35 s 的编队误差鼓包主要由邻机状态链的非原子拼接、测量时间戳丢失以及控制时刻状态不对齐造成。** 参考错拍也已在 R8 中被排除，但由于修复后 reference skew 恒为 0，不能再把剩余误差单独归因于参考链。

## 2. 实验约束与有效性

1. 对照：R7 `V6_ATOMIC_REFERENCE_FIX_20260912` 与 R8 `V6_END_TO_END_TIME_R8_FINAL_20260912`。
2. R8 manifest `success=true`，`approach_abort=false`。
3. 四机正式区间均为 4500 点（50 Hz、90 s）。
4. DoS、执行器故障、LSTM 均保持 OFF。
5. 未修改 Excel、控制器增益、编队几何、leader pinning、PX4 参数或发布频率。
6. 初始门限均通过。R7/R8 起始相对编队误差分别约 0.534/0.367 m、crossing spread 分别约 54/43 ms；该随机初始差异可能影响短暂瞬态，但统计从 8 s 开始，且无法解释 R7 在约 35 s 的宽峰，因此不改变主结论。

## 3. 修改文件

1. `scripts/dos_link_emulator.py`
   - 每个发送端只订阅一个原子 `nav_msgs/Odometry`；
   - 删除独立 Pose/Twist 缓存及异步拼接；
   - 转发时保留源 `header.stamp`、frame、姿态和 twist；
   - 单独记录 relay receive/publish/cache age，不再伪造测量时刻。
2. `scripts/resilient_trajectory_controller.py`
   - 分离 measurement age、transport age、cache age；
   - 根据 Odometry 源时间戳将邻机位置因果对齐到控制时刻；
   - 若 twist 位于 child/body frame，先由四元数旋转到 local/world frame；
   - nominal FORMAL reference 按 `(epoch, sequence)` 缓冲，四机同组后原子提交；
   - 增加 network/reference/formation 三类时间诊断日志。
3. `scripts/paper_experiment.py`
   - UAV1–UAV4 全部 reference packet 携带统一 `(epoch, sequence, source_timestamp)` 元数据。
4. `launch/fixed_wing_backend.launch`
   - 向 relay 传递统一 timing output directory。
5. `scripts/analyze_end_to_end_time_r8.py`
   - 合并 relay/controller 时间链，计算 R7/R8 指标、相关性、分类并绘图。
6. `CMakeLists.txt`
   - 安装新增分析脚本。

## 4. 修复前后数据链

修复前（R7）：

`PoseStamped + TwistStamped -> 两个独立缓存 -> 50 Hz 异步拼成 Odometry -> header.stamp=now -> 控制器只能看到到达/缓存时间`

该链会把不同测量时刻的位置和速度拼成一个“看似同时”的状态，并覆盖原测量时间戳。

修复后（R8）：

`MAVROS Odometry -> 原子缓存 -> relay 原样转发 -> controller 使用 source stamp -> body/child velocity 转 local frame -> 有界因果位置对齐`

网络状态链不再异步拼接，也不再覆盖源时间戳。reference visualization 自身的消息构造不属于邻机网络状态链；controller 只在非法/缺失 stamp 时使用接收时刻作为显式 fallback。

## 5. 参考一致性

- 8–90 s 完整 reference group：4095 组；
- sequence 不一致：0 组；
- same-group fraction：**1.000**；
- reference skew mean/P95/P99/max：**0/0/0/0 ms**；
- UAV2 relay transport delay：mean 12.013 ms，P95 16 ms，max 20 ms；
- UAV3 relay transport delay：mean 12.060 ms，P95 16 ms，max 20 ms。

结论：四机 nominal reference 已按同一 epoch/sequence 原子提交，UAV2/UAV3 的传输延迟不再造成跨组混用。

## 6. 状态时间统计

### 6.1 自机状态 age（ms）

| UAV | Mean | P95 | P99 | Max |
|---|---:|---:|---:|---:|
| UAV1 | 9.340 | 20 | 20 | 24 |
| UAV2 | 16.263 | 24 | 24 | 24 |
| UAV3 | 10.831 | 16 | 16 | 24 |
| UAV4 | 9.433 | 20 | 20 | 24 |
| Overall | 11.467 | 20 | 24 | 24 |

### 6.2 邻机 measurement age（ms）

| Receiver | Mean | P95 | P99 | Max |
|---|---:|---:|---:|---:|
| UAV1 | 26.611 | 36 | 36 | 40 |
| UAV2 | 22.527 | 28 | 28 | 32 |
| UAV3 | 22.535 | 28 | 28 | 32 |
| UAV4 | 25.248 | 36 | 36 | 40 |
| Overall | 24.472 | 32 | 36 | 40 |

绝对 self-neighbor skew：mean **13.211 ms**，P95/P99 **28 ms**，max **32 ms**。这些 age 仍真实存在，但控制器现在能识别并因果对齐，而不是把旧状态误当成当前状态。

## 7. R7 与 R8 编队误差

### 7.1 8–90 s reference formation RMSE（m）

| UAV | R7 | R8 | 变化 |
|---|---:|---:|---:|
| UAV1 | 0.0960 | 0.0491 | -48.87% |
| UAV2 | 0.1012 | 0.0786 | -22.33% |
| UAV3 | 0.1031 | 0.0703 | -31.85% |
| UAV4 | 0.0818 | 0.0621 | -24.01% |

四机平均 RMSE 改善：**31.93%**。

### 7.2 30–40 s 峰值（m）

| UAV | R7 | R8 |
|---|---:|---:|
| UAV1 | 0.3249 | 0.1534 |
| UAV2 | 0.2829 | 0.1463 |
| UAV3 | 0.3356 | 0.2232 |
| UAV4 | 0.2637 | 0.1629 |

跨四机最大峰值由 **0.3356 m** 降到 **0.2232 m**，改善 **33.48%**。误差一阶差分 RMS 改善 **21.45%**。

## 8. 三种编队误差定义核对

8–90 s RMSE（control / atomic / reference，m）：

| UAV | Control | Atomic | Reference | Fake-feedback vector RMSE |
|---|---:|---:|---:|---:|
| UAV1 | 0.0490 | 0.0491 | 0.0491 | 0.0354 |
| UAV2 | 0.0769 | 0.0786 | 0.0786 | 0.0404 |
| UAV3 | 0.0482 | 0.0703 | 0.0703 | 0.0535 |
| UAV4 | 0.0687 | 0.0621 | 0.0621 | 0.0289 |

全局 control-reference 标量差 RMSE 为 **0.0287 m**，向量差 RMSE 为 **0.0406 m**。Atomic 与 reference 基本重合，说明记录端原子快照与离线 reference 计算一致；control error 的差异代表控制器当时实际可见、经因果时间对齐后的状态，不再是日志拼接伪影。

## 9. 时间量与误差相关性

修复后的 30–40 s Pearson 相关系数：

- neighbor measurement age：-0.064（最佳滞后相关 -0.163，+100 ms）；
- self-neighbor skew：-0.081（最佳 -0.120，+100 ms）；
- neighbor measurement spread：-0.088；
- reference skew：不可计算，因为全程恒为 0。

8–90 s 相关性同样较弱（绝对值均小于 0.16）。这并不否定时间问题：R8 已在进入控制律前补偿了可观测 age/skew，因此剩余误差不应继续与原始 age 强相关。更直接的因果证据是同一控制配置下，移除异步拼接并恢复源时间语义后，宽峰、RMSE 和粗糙度同时显著下降。

## 10. 验证与剩余问题

- Python 语法检查通过；launch XML 检查通过；`catkin_make --pkg uav_sim` 通过。
- 原有轨迹、韧性控制和 leader epoch 测试共 32 项通过。
- R8 稳定、无 abort，日志完整。
- 仍有少量高频尖峰，说明剩余项更可能来自调度抖动、PX4/MAVROS 更新相位或真实闭环扰动，而不是 R7 那种持续的端到端时序错误。
- 本轮证据来自单组 R7/R8 对照；若论文需要统计置信度，可在冻结 R8 后另做多 seed 重复，但这不是当前修复成立的阻塞项。

## 11. 最终判定

**A — END-TO-END TIME INCONSISTENCY WAS THE PRIMARY ROOT CAUSE.**

**R7 约 35 s 的编队误差鼓包主要由邻机状态原子性和测量时间语义缺失导致；R8 已修复该主因。**
