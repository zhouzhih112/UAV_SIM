# aco_swarm_bridge

独立的 ROS Noetic/catkin 包，用于把 MATLAB ACO 多无人机搜索路径发送给
UAV0–UAV7 并转换为 PX4/MAVROS 本地位置目标。

本包不会覆盖以下现有内容：

- `leader_control`；
- `~/start_swarm_ban.sh`；
- `~/原始直接改进 (1)`。

ACO 副本、修改版 agent、dispatcher、地图、启动文件和测试均包含在本包内。

## 数据链路

```text
matlab/aco/ysACOmain.m
  └─ 原 ACO best_Path
       └─ exportAndPublishAcoPaths.m
            ├─ output/aco_paths.xlsx
            ├─ output/aco_paths.json
            └─ TCP JSON :15000
                  └─ task_dispatcher_node
                       ├─ /uav0/task_path  nav_msgs/Path
                       ├─ ...
                       └─ /uav7/task_path  nav_msgs/Path
                            └─ aco_swarm_agent_node
                                 └─ /plane_N/mavros/setpoint_position/local
```

修改版 `aco_swarm_agent_node` 由原 `swarm_agent_node` 派生，保留其编队、
MAVROS 和动态 `uav_count` 逻辑，同时增加每机 ACO 路径任务。它属于
`aco_swarm_bridge` 包，不会修改或覆盖 `leader_control`。

## 地图与 ACO 参数

默认使用本机已有 `village_recon.sdf`，任务搜索区域为 5 km × 5 km：

- 40×40 栅格，125 m/格；
- 地图原点 `(-625,-625)` m；
- 8 架 UAV，飞行高度 30 m；
- 6 只蚂蚁、12 轮迭代；
- 路径阶段长度 `[6,8,10,12]`；
- 所有路径从真实 UAV 出生点开始。

配置集中在 [aco_default_config.m](matlab/aco/aco_default_config.m)。5 km 尺度通过
接口层的 125 m/格坐标换算实现，ACO 仍使用 40×40 栅格，计算规模不会随物理尺度放大。
ACO 的路径生成、信息素更新与代价函数调用链保持不变。

## 构建

```bash
cd ~/catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make --pkg aco_swarm_bridge
source devel/setup.bash
```

## 运行

不要同时启动旧的 `leader_control/swarm_agent_node`，否则两个节点会向同一架
PX4 发布 setpoint。

### 独立图形界面

本包提供独立的 PyQt5 控制台，只仿照 `catkin_gcs` 的界面风格，不导入、扩展
或修改 `catkin_gcs`：

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roslaunch aco_swarm_bridge aco_swarm_gui.launch
```

界面按 `catkin_gcs` 的顶栏风格分为两页：“任务规划与仿真”集中放置场景布置、
仿真启动、ACO任务和8机状态；“摄像头载荷”显示8路机载画面。场景配置可选择
Gazebo 世界、调整正方形搜索区域边长与任务高度，并明确显示40×40栅格分辨率
和8机出生点；这些参数会同步传给 Gazebo 启动和 MATLAB ACO 导出。界面只停止
由自身启动的进程，不会全局结束其他 ROS 节点。

第二页提供2×4摄像头载荷画面墙，订阅
`/plane_0/gimbal/camera/image_raw` 至 `/plane_7/gimbal/camera/image_raw`，显示
每路分辨率、编码和在线状态。画面区已为后续目标框、类别、置信度及检测数量
叠加预留位置。

### 命令行运行

本机8机 Gazebo SITL 推荐使用一键入口。它会同时启动村庄地图、8个 PX4、
8个 MAVROS、dispatcher 和8个新 agent：

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
roslaunch aco_swarm_bridge aco_swarm_full_8.launch
```

如果 Gazebo 已由别的 launch 启动，先在那个终端按 `Ctrl-C`，避免两个
`gzserver` 争用默认端口。只启动8机仿真、不启动 ACO 接口时可用：

```bash
roslaunch aco_swarm_bridge aco_swarm_sitl_8.launch
```

确认8路 MAVROS 均连接：

```bash
for i in {0..7}; do
  rostopic echo -n1 /plane_${i}/mavros/state | rg 'connected|mode'
done
```

已有外部 PX4/MAVROS 仿真时，同一台计算机只启动 dispatcher 和8个新 agent：


```bash
roslaunch aco_swarm_bridge aco_swarm_system.launch
```

分布式机载运行时，中央机只启动 dispatcher：

```bash
roslaunch aco_swarm_bridge aco_swarm_system.launch start_agents:=false
```

各机分别运行本包的新脚本：

```bash
bash ~/catkin_ws/src/noformation/scripts/start_aco_swarm_agent.sh 0 8
bash ~/catkin_ws/src/noformation/scripts/start_aco_swarm_agent.sh 1 8
# ...
bash ~/catkin_ws/src/noformation/scripts/start_aco_swarm_agent.sh 7 8
```

然后运行本包内 MATLAB 副本：

```matlab
cd('/home/lu/catkin_ws/src/noformation/matlab/aco');
aco_cfg = aco_default_config();
run('ysACOmain.m');
```

MATLAB 与 ROS 不在同一台机器时，在 MATLAB 启动前设置：

```bash
export ACO_DISPATCHER_HOST=192.168.1.100
```

ACO 完成后会导出 `output/aco_paths.xlsx` 和 `output/aco_paths.json`，并通过
TCP 发布路径。也可以重放 JSON：

包内已附带一次固定随机种子完整运行生成的示例 Excel 和 JSON，可直接检查或
重放；再次运行 `ysACOmain.m` 会更新这两个文件。

```bash
rosrun aco_swarm_bridge send_task_file.py \
  ~/catkin_ws/src/noformation/matlab/aco/output/aco_paths.json
```

## 参数修改示例

```matlab
aco_cfg = aco_default_config();
aco_cfg.ant_count = 8;
aco_cfg.iterations = 16;
aco_cfg.stage_iterations = [4,8,12,16];
aco_cfg.flight_altitude_m = 35;
aco_cfg.show_plots = false;
run('ysACOmain.m');
```

`stage_iterations` 与 `path_steps` 必须等长，且最后一个阶段必须覆盖全部迭代。

## TCP 格式

TCP 使用一行一个 UTF-8 JSON，可发送一架或聚合发送多架：

```json
{
  "paths": [
    {
      "uav_id": 0,
      "frame_id": "map",
      "waypoints": [[0.0, 0.0, 30.0], [20.0, 10.0, 30.0]]
    }
  ]
}
```

dispatcher 校验 UAV ID、非空路径、坐标有限值、消息大小和航点数量，并返回
JSON ACK。`/uavN/task_path` 使用 latch publisher，晚启动的 agent 也会收到最近任务。

## 坐标与安全

- `frame_id=map`：集群全局 ENU；agent 按本机出生点转换为 MAVROS local ENU。
- `frame_id=local` 或 `local_origin`：直接作为本机 local ENU。
- 收到有效任务后 agent 会请求解锁并切换 OFFBOARD。
- 空 `nav_msgs/Path` 可取消任务；完成后保持最后航点，不自动返航或降落。
- 首次运行必须使用 SITL，核对 ENU/NED、出生点、障碍物、高度和航点容差。

## 验证

MATLAB 接口快速检查：

```matlab
smokeTestAcoInterface();
```

ROS 检查：

```bash
rostopic type /uav0/task_path
rostopic echo -n1 /uav0/task_path/header
rostopic hz /plane_0/mavros/setpoint_position/local
rosnode info /aco_swarm_agent_0
```

自动测试覆盖 TCP 协议；端到端验证覆盖 JSON → dispatcher → `nav_msgs/Path`
→ UAV agent → MAVROS local setpoint。
