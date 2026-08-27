# UAV_SIM PX4/Gazebo 多机仿真交接报告

## 任务目标与当前结论

本项目需要使用 ROS 1 Noetic、Gazebo Classic、PX4 SITL 和 MAVROS 仿真 4 架固定翼 VTOL。四机先垂直起飞到 50 m，完成前转换后，再跟踪 Excel 中的 `x、y、h、V、chi、gamma、mu、alpha、beta、p、q、r、T`，同时执行 DoS 与执行器故障场景并在 GUI 中显示闭环结果。

当前阻塞点不是 Excel 或控制器，而是 PX4/Gazebo 多实例启动。现场已经确认两类不同故障：

1. 历史 PX4 daemon 未退出，导致 `plane_1` 报 `PX4 server already running for instance 1`，外层却误显示 `PX4 launch for plane_1 exited with code 0`。
2. 清除残留实例后，四机仍按顺序生成。第一架启用 Gazebo lockstep 后，第二架卡在 `/gazebo/spawn_sdf_model`，PX4 持续输出 `simulator_mavlink poll timeout 0, 111`。这是顺序生成与 lockstep 的启动时序死锁。

建议下一步保留 lockstep，不降低仿真确定性；将四个 PX4、MAVROS 和 `spawn_model` 请求并行发出，之后统一等待四个模型和四路 MAVROS 连接。

## 当前启动链与数据状态

启动命令：

```bash
cd ~/catkin_ws
source devel/setup.bash
roslaunch uav_sim uav_excel_sim_gui.launch
```

调用关系：

```text
uav_excel_sim_gui.launch
  -> uav_excel_sim_gui.py
     -> fixed_wing_backend.launch
        -> Gazebo village_recon.sdf
        -> spawn_px4_vtol_sitl.py
           -> 4 x spawn_px4_vtol_instance.launch
              -> run_px4_sitl.py
              -> gazebo_ros/spawn_model
              -> MAVROS
        -> vtol_takeoff_controller.py
        -> dos_link_emulator.py
        -> resilient_trajectory_controller.py
        -> gazebo_actual_recorder.py
```

默认工作簿名称保持为：

```text
UAV_dataset_4uav_ros_vtol_combined.xlsx
```

该默认文件已经被更新数据直接覆盖，没有修改启动参数中的文件名。当前 SHA256：

```text
ae158aac0d5e970f4295131356459779b088e509d530f6d9aef97e9466e30b2d
```

校验结果为：每架 18001 个样本、总时长 90 s、9 个 DoS 事件、3 个执行器故障事件、最小参考间距 32.345 m。工作簿已通过 `validate_paper_experiment.py` 校验。

GUI 参数 `auto_load_excel` 已恢复为 `true`。但当前实现仅在窗口创建后调用 `load_file(default_excel)`，不会自动调用 `start_scene()`。若需求是“窗口出现后自动启动 Gazebo/PX4”，需要在 Excel 异步导入成功的 `_finish_load()` 末尾受控调用一次 `start_scene()`，同时增加防重入标志，不能在导入失败或后端已运行时重复启动。

## 已经完成的修改

GUI 已增加 `cleanup_stale_uav_sim_processes()`，在以下三个时机执行：

- GUI 显示前；
- 启动物理后端前；
- GUI 关闭并终止后端后。

清理逻辑只匹配本项目的 `spawn_px4_vtol_instance.launch` 进程组和工作目录包含 `uav_sim_px4/sitl_standard_vtol_*` 的 PX4 进程，不使用宽泛的 `killall`。它先发送 `SIGINT`，等待 2 秒后对仍存活的进程组发送 `SIGTERM`，最后删除：

```text
/tmp/px4-sock-0
/tmp/px4-sock-1
/tmp/px4-sock-2
/tmp/px4-sock-3
```

该修改已解决旧 `plane_1` daemon 占用问题。独立验证时，清理前 PX4 明确输出 `PX4 server already running for instance 1`；清理后 instance 1 能进入 `Waiting for simulator to accept connection on TCP port 4561`。

此外，云台 controller spawner 默认关闭，因为当前飞行实验不控制云台，提前等待不存在的 `controller_manager` 会干扰启动。GUI 自动导入参数和默认 Excel 覆盖也已完成。Python 语法、launch XML、catkin 构建及工作簿校验均已通过。

## 当前故障的证据链

失败现场的进程与端口状态：

```text
plane_0 PX4 正在运行，instance=0
plane_1 PX4 正在运行，instance=1
plane_1 gazebo_ros/spawn_model 长时间不退出
Gazebo 在 TCP 4560 监听
TCP 4561 尚未监听
MAVROS 占用 UDP 14540、14541
```

日志顺序：

```text
Launching PX4 SITL plane_0
SpawnModel: Successfully spawned entity
Gazebo model standard_vtol_0 is ready
Launching PX4 SITL plane_1
Calling service /gazebo/spawn_sdf_model
随后长期无 SpawnModel success
PX4 重复 simulator_mavlink poll timeout 0, 111
```

此时 `/gazebo/get_world_properties` 和 `/gazebo/get_physics_properties` 也无法响应，证明不是单纯 PX4 日志噪声，而是 Gazebo 服务线程/仿真更新已被锁步等待卡住。

四个 SDF 中 MAVLink 插件使用独立端口，例如：

```xml
<!-- plane_0 -->
<mavlink_tcp_port>4560</mavlink_tcp_port>
<mavlink_udp_port>14560</mavlink_udp_port>

<!-- plane_1 -->
<mavlink_tcp_port>4561</mavlink_tcp_port>
<mavlink_udp_port>14561</mavlink_udp_port>
```

因此不是端口配置重复。关键配置是每架都启用了：

```xml
<enable_lockstep>true</enable_lockstep>
<use_tcp>true</use_tcp>
```

当前生成器在每次 `Popen()` 后立即执行 `_wait_for_model()`，确认当前模型后还等待 `spawn_interval=2.0`，然后才启动下一架。这种串行启动依赖第一架迅速完成 PX4/Gazebo握手，存在稳定性问题。

## 建议修改算法

主要修改 `spawn_px4_vtol_sitl.py`，不要先关闭 lockstep。把当前串行逻辑：

```python
for each UAV:
    Popen(instance_launch)
    wait_for_this_model()
    sleep(spawn_interval)
wait_for_all_fcus()
```

改为两个阶段：

```python
# 阶段一：快速发出全部实例启动请求
for each UAV:
    child = Popen(instance_launch, start_new_session=True)
    children.append(child)
    sleep(a_small_stagger_only_if_required)

# 阶段二：统一检查
wait_for_all_models({standard_vtol_0, ..., standard_vtol_3})
wait_for_all_fcus()
set physical_backend_ready = True
```

建议启动错峰不超过 0.1～0.2 s，或直接为 0；不要再等待上一架模型生成成功后才启动下一架。PX4 官方 `multi_uav_mavros_sitl*.launch` 也是同时声明多个实例，由 roslaunch 并行启动。

新的 `wait_for_all_models()` 应满足：

- 一次读取 `get_world_properties().model_names`，计算四架缺失集合；
- 每轮检查所有 child 的退出状态；
- 错误信息必须包含真实失败实例和嵌套 roslaunch 日志位置；
- 更新 `/uav_sim/spawned_count` 为当前已出现模型数量；
- 有总超时，不能永久阻塞；
- 只有模型和 MAVROS 全部就绪后才能设置 `/uav_sim/physical_backend_ready=true`。

应修复 `_wait_for_model()` 中使用 `self.children[-1]` 的问题。该写法默认最后一个 child 就是当前 index，在并行后会错误归因。建议保存：

```python
self.children_by_index[index] = child
```

清理时仍应遍历所有独立进程组。外层 `code 0` 只是嵌套 roslaunch 完成清理后的返回值，不代表内部 PX4 正常；如需更好的诊断，可让每个子 launch 将 PX4 stdout 写入独立文件，或在异常信息中提示读取对应 `roslaunch-*.log`。

## 不建议的处理方式

- 不要继续更换 Excel：错误发生在轨迹执行前。
- 不要通过放宽速度阈值解决：此时尚未起飞。
- 不要删除或重命名默认工作簿。
- 不要用 `killall px4`、`killall roslaunch`，可能误杀用户的其他 PX4/ROS 项目。
- 不建议为了绕过启动问题直接永久关闭 lockstep；论文对比需要尽量保持确定的仿真时间推进。
- 不要把 `libcurl fuel.gazebosim.org` 网络错误当作当前主因；world 和模型均使用本地资源。

## 修改后的验证流程

先关闭 GUI，确认清理逻辑执行，然后构建：

```bash
cd ~/catkin_ws
catkin_make --pkg uav_sim
source devel/setup.bash
roslaunch uav_sim uav_excel_sim_gui.launch
```

验收顺序：

1. GUI 启动前无历史 `spawn_px4_vtol_instance` 和 `px4-sock-0...3`。
2. 默认 Excel 自动导入，GUI 不重复启动后端。
3. Gazebo 中出现 `standard_vtol_0...3` 四个模型。
4. TCP 4560～4563 均建立 Gazebo/PX4 连接，而不只是 LISTEN。
5. `/plane_0...3/mavros/state` 的 `connected` 均为 true。
6. `/uav_sim/spawned_count=4`，`/uav_sim/physical_backend_ready=true`。
7. 后端就绪前不允许起飞；就绪后先垂直起飞至 50 m，再执行前转换和 Excel 闭环轨迹。
8. 关闭 GUI 后所有子 roslaunch、PX4、MAVROS、gzserver/gzclient 均退出，四个 `/tmp/px4-sock-*` 被清除。

可用检查命令：

```bash
rosparam get /uav_sim/spawned_count
rosparam get /uav_sim/physical_backend_ready
rostopic echo -n 1 /plane_0/mavros/state
rostopic echo -n 1 /plane_1/mavros/state
rosservice call /gazebo/get_world_properties '{}'
ss -lntp | grep -E '4560|4561|4562|4563'
ps -ef | grep -E 'spawn_px4_vtol_instance|px4_sitl_default/bin/px4|mavros_node'
```

最终判据不是“模型出现在侧栏”，而是四个模型、四个 PX4 simulator 连接、四路 MAVROS 和后端 ready 参数同时成立。
