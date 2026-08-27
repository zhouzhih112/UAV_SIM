#include <ros/ros.h> 
#include <geometry_msgs/PoseStamped.h> 
#include <geometry_msgs/Point.h> 
#include <geometry_msgs/PoseArray.h> 
#include <geometry_msgs/TwistStamped.h> 
#include <nav_msgs/Path.h>
#include <std_msgs/Int32.h> 
#include <std_msgs/String.h> 
#include <mavros_msgs/CommandBool.h> 
#include <mavros_msgs/SetMode.h> 
#include <mavros_msgs/State.h> 
#include <mavros_msgs/CommandVtolTransition.h> 
#include <mavros_msgs/ParamSet.h> 
#include <mavros_msgs/PositionTarget.h> 
#include <cmath> 
#include <string> 
#include <vector> 
#include <algorithm> 
#include <exception>
#include <sstream>
#include <stdexcept>
#include <boost/bind.hpp> 

// =======================================================
// 全动态通用智能体状态机变量
// =======================================================
constexpr int FORMATION_TYPE_COUNT = 4;
constexpr int MAX_CLUSTER_SIZE = 6;
constexpr int DEFAULT_UAV_COUNT = 9;

int total_uavs = DEFAULT_UAV_COUNT;
std::vector<int> cluster_offsets;
std::vector<int> formation_members;
int global_id = 0;                      
int current_role = 0; // 0:STANDBY(待命悬停), 1:LEADER(战术长机), 2:FOLLOWER(护卫僚机)
int my_leader_id = 0; // 如果是僚机，其归属的长机ID

std::string sys_cmd = "";               
std::string traj_cmd = "TRAJ_HOVER";    
bool is_taking_off = false;             
bool is_reorganizing = false;           
double traj_timer = 0.0;                
double reorg_timer = 0.0;               
geometry_msgs::Point target_wp;         

// 航线连续执行弹仓队列
std::vector<geometry_msgs::Point> route_queue; 

// MATLAB ACO 任务路径。frame_id=map 时坐标为集群全局 ENU；frame_id=local
// 时坐标直接视为本机 MAVROS local ENU。任务模式独立于编队角色并具有控制优先级。
nav_msgs::Path task_path;
size_t task_waypoint_index = 0;
bool task_mode_active = false;
bool task_completed = false;
double task_waypoint_tolerance = 2.0;
double spawn_spacing = 10.0;

int formation_type = 0;
double formation_spacing = 20.0;
bool has_local_formation_config = false;
ros::Publisher sys_cmd_pub;             
geometry_msgs::PoseStamped uav_actual_pose; 

// =======================================================
// 模式 4/5 的平滑 PID 跟踪器。模式 0~3 的仿射控制不会使用这些参数。
// =======================================================
double pid_kp = 0.25;
double pid_ki = 0.01;
double pid_kd = 0.12;
double pid_integral_limit = 2.0;
double pid_max_xy_velocity = 1.5;
double pid_filter_gain = 0.10;
double altitude_kp = 0.8;
double max_vertical_speed = 2.5;
double takeoff_altitude = 50.0;
double formation_blend_start_altitude = 8.0;
double formation_blend_end_altitude = 45.0;
double global_rep_x = 0.0, global_rep_y = 0.0;

// PDF 中四种标称队形的跟随者仿射权重 W。
// 行对应逻辑节点 3、4、5，列对应三个仿射基准节点 0、1、2。
const double W_TEMPLATE[FORMATION_TYPE_COUNT][3][3] = {
    { {-1.0,  2.0, 0.0}, {-1.0,  1.0, 1.0}, {-1.0,  0.0, 2.0} },
    { {-1.0,  2.0, 0.0}, {-1.0,  0.0, 2.0}, {-2.0,  3.0, 0.0} },
    { { 1.0, -2.0, 2.0}, { 2.0, -3.0, 2.0}, { 2.0, -2.0, 1.0} },
    { { 1.0, -4.0/3.0, 4.0/3.0},
      { 0.0, -1.0/3.0, 4.0/3.0},
      { 0.0, -4.0/3.0, 7.0/3.0} }
};

// Formation 3 使用 A=9I 消除分数；其余队形使用 A=I。
const double A_SCALE[FORMATION_TYPE_COUNT] = {1.0, 1.0, 1.0, 9.0};

using StressMatrix = std::vector<std::vector<double>>;
// 索引顺序：[formation_type][cluster_member_count]。
std::vector<std::vector<StressMatrix>> stress_matrices;

StressMatrix build_stress_matrix(int type, int member_count) {
    StressMatrix omega(member_count, std::vector<double>(member_count, 0.0));
    if (type < 0 || type >= FORMATION_TYPE_COUNT || member_count <= 3) {
        return omega;
    }

    const int follower_count = std::min(member_count - 3, 3);
    const double a = A_SCALE[type];
    for (int follower = 0; follower < follower_count; ++follower) {
        const int follower_index = 3 + follower;

        // 左上角：-W^T A W
        for (int leader_i = 0; leader_i < 3; ++leader_i) {
            for (int leader_j = 0; leader_j < 3; ++leader_j) {
                omega[leader_i][leader_j] -=
                    a * W_TEMPLATE[type][follower][leader_i]
                      * W_TEMPLATE[type][follower][leader_j];
            }
        }

        // 右上角 W^T A、左下角 A W、右下角 -A
        for (int leader = 0; leader < 3; ++leader) {
            const double value = a * W_TEMPLATE[type][follower][leader];
            omega[leader][follower_index] += value;
            omega[follower_index][leader] += value;
        }
        omega[follower_index][follower_index] -= a;
    }
    return omega;
}

bool initialize_stress_matrices() {
    stress_matrices.assign(
        FORMATION_TYPE_COUNT,
        std::vector<StressMatrix>(MAX_CLUSTER_SIZE + 1));

    for (int type = 0; type < FORMATION_TYPE_COUNT; ++type) {
        for (int follower = 0; follower < 3; ++follower) {
            const double affine_sum =
                W_TEMPLATE[type][follower][0]
              + W_TEMPLATE[type][follower][1]
              + W_TEMPLATE[type][follower][2];
            if (std::abs(affine_sum - 1.0) > 1e-9) {
                ROS_FATAL("W row violates W*1=1: type=%d follower=%d.",
                          type, follower);
                return false;
            }
        }

        for (int count = 1; count <= MAX_CLUSTER_SIZE; ++count) {
            stress_matrices[type][count] = build_stress_matrix(type, count);
            const StressMatrix& omega = stress_matrices[type][count];

            for (int i = 0; i < count; ++i) {
                double row_sum = 0.0;
                for (int j = 0; j < count; ++j) {
                    row_sum += omega[i][j];
                    if (std::abs(omega[i][j] - omega[j][i]) > 1e-9) {
                        ROS_FATAL("Generated Omega is not symmetric: type=%d count=%d.", type, count);
                        return false;
                    }
                }
                if (std::abs(row_sum) > 1e-9) {
                    ROS_FATAL("Generated Omega violates Omega*1=0: type=%d count=%d row=%d.",
                              type, count, i);
                    return false;
                }
            }
        }
    }
    return true;
}

const StressMatrix* get_stress_matrix(int type, int member_count) {
    if (type < 0 || type >= FORMATION_TYPE_COUNT
        || member_count < 1 || member_count > MAX_CLUSTER_SIZE
        || stress_matrices.empty()) {
        return nullptr;
    }
    return &stress_matrices[type][member_count];
}

std::vector<geometry_msgs::PoseStamped> uav_poses;
std::vector<geometry_msgs::TwistStamped> uav_vels;
std::vector<bool> pose_received;
geometry_msgs::PoseArray current_basis;
bool has_basis = false;

bool valid_uav_id(int id) {
    return id >= 0 && id < total_uavs;
}

void initialize_cluster_layout() {
    cluster_offsets.clear();
    cluster_offsets.push_back(0);

    int assigned = 0;
    int remaining = total_uavs;
    while (remaining > 0) {
        int cluster_size = std::min(remaining, MAX_CLUSTER_SIZE);
        const int tail_size = remaining - cluster_size;

        // 尾部只剩 1/2 架时，从当前组让出节点，保证下一组至少有 3 架。
        if (tail_size == 1) cluster_size -= 2;
        else if (tail_size == 2) cluster_size -= 1;

        assigned += cluster_size;
        remaining -= cluster_size;
        cluster_offsets.push_back(assigned);
    }
}

int get_cluster_index(int id) {
    if (!valid_uav_id(id) || cluster_offsets.size() < 2) return -1;
    const auto upper = std::upper_bound(cluster_offsets.begin(), cluster_offsets.end(), id);
    return static_cast<int>(upper - cluster_offsets.begin()) - 1;
}

int get_cluster_start(int id) {
    const int index = get_cluster_index(id);
    return (index >= 0) ? cluster_offsets[index] : -1;
}

int get_cluster_end(int id) {
    const int index = get_cluster_index(id);
    return (index >= 0) ? cluster_offsets[index + 1] : -1;
}

int get_cluster_member_count(int id) {
    const int start = get_cluster_start(id);
    const int end = get_cluster_end(id);
    return (start >= 0 && end >= start) ? (end - start) : 0;
}

// 判断两架飞机是否属于同一个 3~6 机仿射子集群，防止应力计算越界串线。
bool is_same_cluster(int id1, int id2) {
    return valid_uav_id(id1) && valid_uav_id(id2)
        && get_cluster_start(id1) == get_cluster_start(id2);
}

// 相对物理出生点。间距与 Gazebo launch 的 /aco_swarm_spawn_spacing 一致。
void get_spawn_pos(int id, double &sx, double &sy) {
    static const double initial_x[9] = {0.0, 0.0, 0.0, -1.0, -1.0, -1.0, -2.0, -2.0, -2.0};
    static const double initial_y[9] = {0.0, 1.0, -1.0, 1.0, 0.0, -1.0, 0.0, 1.0, -1.0};
    if (id < 0) {
        sx = 0.0;
        sy = 0.0;
        return;
    }
    if (id < 9) {
        sx = initial_x[id] * spawn_spacing;
        sy = initial_y[id] * spawn_spacing;
        return;
    }

    static const double column_y[3] = {0.0, 1.0, -1.0};
    sx = -spawn_spacing * (id / 3);
    sy = column_y[id % 3] * spawn_spacing;
}

std::vector<int> get_formation_members(int leader_id) {
    if (valid_uav_id(leader_id)
        && my_leader_id == leader_id
        && !formation_members.empty()) {
        return formation_members;
    }

    // 兼容旧版 FOLLOWER:<leader_id> 指令：未携带成员列表时退回连续 ID 分组。
    std::vector<int> members;
    if (!valid_uav_id(leader_id)) return members;
    members.push_back(leader_id);
    for (int id = get_cluster_start(leader_id); id < get_cluster_end(leader_id); ++id) {
        if (id != leader_id) members.push_back(id);
    }
    return members;
}

int get_formation_member_count(int leader_id) {
    return static_cast<int>(get_formation_members(leader_id).size());
}

bool is_formation_member(int id, int leader_id) {
    const std::vector<int> members = get_formation_members(leader_id);
    return std::find(members.begin(), members.end(), id) != members.end();
}

bool configure_formation_members(
    const std::string& encoded_members,
    int leader_id,
    std::vector<int>& parsed_members) {
    std::vector<int> raw_members;
    std::stringstream stream(encoded_members);
    std::string token;
    while (std::getline(stream, token, ',')) {
        if (token.empty()) continue;
        try {
            size_t consumed = 0;
            const int id = std::stoi(token, &consumed);
            if (consumed != token.size() || !valid_uav_id(id)
                || std::find(raw_members.begin(), raw_members.end(), id) != raw_members.end()) {
                return false;
            }
            raw_members.push_back(id);
        } catch (const std::exception&) {
            return false;
        }
    }

    if (raw_members.size() < 3 || raw_members.size() > MAX_CLUSTER_SIZE
        || std::find(raw_members.begin(), raw_members.end(), leader_id) == raw_members.end()
        || std::find(raw_members.begin(), raw_members.end(), global_id) == raw_members.end()) {
        return false;
    }

    // 统一约定逻辑节点 0 是长机，其余节点保持 UI 下发顺序。
    parsed_members.clear();
    parsed_members.push_back(leader_id);
    for (const int id : raw_members) {
        if (id != leader_id) parsed_members.push_back(id);
    }
    return true;
}

// 逻辑 ID 0 始终对应当前长机，其余成员使用 UI 下发的实际簇顺序。
int get_logical_id(int phys_id, int leader_id) {
    const std::vector<int> members = get_formation_members(leader_id);
    for (size_t logical = 0; logical < members.size(); ++logical) {
        if (members[logical] == phys_id) return static_cast<int>(logical);
    }
    return -1;
}

int get_physical_id(int logical_id, int leader_id) {
    const std::vector<int> members = get_formation_members(leader_id);
    if (logical_id < 0 || logical_id >= static_cast<int>(members.size())) {
        return -1;
    }
    return members[logical_id];
}

bool has_valid_formation_matrix() {
    return formation_type >= 0 && formation_type < FORMATION_TYPE_COUNT;
}

bool is_pid_formation() {
    return formation_type == 4 || formation_type == 5;
}

double takeoff_formation_blend(double altitude) {
    const double altitude_span =
        formation_blend_end_altitude - formation_blend_start_altitude;
    if (altitude_span <= 1e-6) {
        return (altitude >= formation_blend_end_altitude) ? 1.0 : 0.0;
    }

    const double progress =
        (altitude - formation_blend_start_altitude) / altitude_span;
    // smoothstep：低空先垂直拉开安全高度，再无突变地展开到任务队形。
    const double clamped = std::max(0.0, std::min(1.0, progress));
    return clamped * clamped * (3.0 - 2.0 * clamped);
}

// 使用动态生成的 Omega 计算当前节点的仿射目标。
bool compute_affine_target(int logical_id, int leader_id, double &target_x, double &target_y) {
    const int member_count = get_formation_member_count(leader_id);
    if (!has_valid_formation_matrix()
        || current_basis.poses.size() < 3
        || logical_id < 0
        || logical_id >= member_count) {
        return false;
    }

    if (logical_id < 3) {
        target_x = current_basis.poses[logical_id].position.x;
        target_y = current_basis.poses[logical_id].position.y;
        return true;
    }

    const StressMatrix* omega = get_stress_matrix(formation_type, member_count);
    if (!omega) return false;

    const double denominator = -(*omega)[logical_id][logical_id];
    if (std::abs(denominator) < 1e-9) return false;

    target_x = 0.0;
    target_y = 0.0;
    for (int logical_j = 0; logical_j < member_count; ++logical_j) {
        if (logical_j == logical_id) continue;

        const int physical_j = get_physical_id(logical_j, leader_id);
        if (physical_j < 0) continue;

        double point_x = 0.0;
        double point_y = 0.0;
        if (logical_j < 3) {
            point_x = current_basis.poses[logical_j].position.x;
            point_y = current_basis.poses[logical_j].position.y;
        } else {
            if (!pose_received[physical_j]) return false;
            double spawn_jx = 0.0, spawn_jy = 0.0;
            get_spawn_pos(physical_j, spawn_jx, spawn_jy);
            point_x = uav_poses[physical_j].pose.position.x + spawn_jx;
            point_y = uav_poses[physical_j].pose.position.y + spawn_jy;
        }

        const double weight = (*omega)[logical_id][logical_j] / denominator;
        target_x += weight * point_x;
        target_y += weight * point_y;
    }
    return true;
}

// 模式 4/5 使用长机坐标系下的 V 字/一字目标，不依赖仿射应力矩阵。
bool compute_pid_formation_target(
    int logical_id,
    int leader_id,
    double &target_x,
    double &target_y,
    double &target_z,
    double &target_yaw) {
    if (!is_pid_formation()
        || logical_id < 1
        || !valid_uav_id(leader_id)
        || !pose_received[leader_id]) {
        return false;
    }

    const int follower_index = logical_id - 1;
    const int rank = (follower_index + 2) / 2;
    const double side = ((follower_index + 1) % 2 != 0) ? -1.0 : 1.0;
    const double local_x = side * rank * formation_spacing;
    const double local_y =
        (formation_type == 4) ? -rank * formation_spacing : 0.0;

    double leader_spawn_x = 0.0, leader_spawn_y = 0.0;
    get_spawn_pos(leader_id, leader_spawn_x, leader_spawn_y);
    const geometry_msgs::PoseStamped& leader_pose = uav_poses[leader_id];
    const auto& q = leader_pose.pose.orientation;
    target_yaw = atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));

    const double leader_global_x =
        leader_pose.pose.position.x + leader_spawn_x;
    const double leader_global_y =
        leader_pose.pose.position.y + leader_spawn_y;
    target_x =
        leader_global_x
        + local_x * cos(target_yaw) - local_y * sin(target_yaw);
    target_y =
        leader_global_y
        + local_x * sin(target_yaw) + local_y * cos(target_yaw);
    target_z = leader_pose.pose.position.z;
    return true;
}

void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg, int index) { 
    if (valid_uav_id(index)) {
        uav_poses[index] = *msg; 
        pose_received[index] = true;
        if (index == global_id) uav_actual_pose = *msg; 
    }
}

void velCb(const geometry_msgs::TwistStamped::ConstPtr& msg, int index) {
    if (valid_uav_id(index)) uav_vels[index] = *msg;
}

void roleCb(const std_msgs::String::ConstPtr& msg) {
    std::string data = msg->data;
    if (data == "LEADER" || data.find("LEADER:") == 0) {
        std::vector<int> parsed_members;
        if (data.find("LEADER:") == 0
            && !configure_formation_members(data.substr(7), global_id, parsed_members)) {
            ROS_ERROR("UAV %d: rejected invalid leader member list '%s'.",
                      global_id, data.c_str());
            return;
        }
        my_leader_id = global_id;
        formation_members = parsed_members;
        if (current_role != 1) {
            current_role = 1;
            ROS_INFO("UAV %d: [SYS] Role set to LEADER with %zu members.",
                     global_id, get_formation_members(global_id).size());
        }
    } else if (data.find("FOLLOWER:") == 0) {
        try {
            const std::string follower_data = data.substr(9);
            const size_t separator = follower_data.find(':');
            const std::string leader_text = follower_data.substr(0, separator);
            size_t consumed = 0;
            const int leader_id = std::stoi(leader_text, &consumed);
            if (consumed != leader_text.size()) {
                throw std::invalid_argument("leader ID contains trailing characters");
            }
            if (!valid_uav_id(leader_id)) {
                ROS_ERROR("UAV %d: rejected invalid leader ID %d (uav_count=%d).",
                          global_id, leader_id, total_uavs);
                return;
            }

            std::vector<int> parsed_members;
            if (separator != std::string::npos
                && !configure_formation_members(
                    follower_data.substr(separator + 1), leader_id, parsed_members)) {
                ROS_ERROR("UAV %d: rejected invalid follower member list '%s'.",
                          global_id, data.c_str());
                return;
            }

            current_role = 2;
            my_leader_id = leader_id;
            formation_members = parsed_members;
            ROS_INFO("UAV %d: [SYS] Role set to FOLLOWER of UAV-%d with %zu members.",
                     global_id, my_leader_id,
                     get_formation_members(my_leader_id).size());
        } catch (const std::exception& e) {
            ROS_ERROR("UAV %d: invalid role command '%s': %s",
                      global_id, data.c_str(), e.what());
        }
    } else if (data == "STANDBY") {
        current_role = 0;
        my_leader_id = global_id;
        formation_members.clear();
        ROS_INFO("UAV %d: [SYS] Role set to STANDBY! Hovering and waiting for orders.", global_id);
    }
}

void routePathCb(const geometry_msgs::PoseArray::ConstPtr& msg) {
    if (current_role != 1 || msg->poses.empty()) return; 
    route_queue.clear(); 
    for(size_t i = 0; i < msg->poses.size(); i++) { route_queue.push_back(msg->poses[i].position); }
    target_wp = route_queue[0]; traj_cmd = "TRAJ_WAYPOINT"; sys_cmd = "FLYING";
    ROS_INFO("UAV %d (Leader): Route loaded. Total %lu waypoints.", global_id, route_queue.size());
}

void taskPathCb(const nav_msgs::Path::ConstPtr& msg) {
    if (msg->poses.empty()) {
        task_path.poses.clear();
        task_waypoint_index = 0;
        task_mode_active = false;
        task_completed = false;
        ROS_WARN("UAV %d: empty task path received; ACO task mode cancelled.",
                 global_id);
        return;
    }

    const std::string frame = msg->header.frame_id.empty()
        ? "map" : msg->header.frame_id;
    if (frame != "map" && frame != "local" && frame != "local_origin") {
        ROS_ERROR("UAV %d: rejected task path frame '%s'; expected map or local.",
                  global_id, frame.c_str());
        return;
    }
    for (size_t i = 0; i < msg->poses.size(); ++i) {
        const geometry_msgs::Point& point = msg->poses[i].pose.position;
        if (!std::isfinite(point.x) || !std::isfinite(point.y)
            || !std::isfinite(point.z)) {
            ROS_ERROR("UAV %d: rejected task path with non-finite waypoint %zu.",
                      global_id, i);
            return;
        }
    }

    task_path = *msg;
    task_path.header.frame_id = frame;
    task_waypoint_index = 0;
    task_mode_active = true;
    task_completed = false;
    sys_cmd = "FLYING";
    ROS_INFO("UAV %d: accepted ACO task path with %zu waypoints in frame '%s'.",
             global_id, task_path.poses.size(), frame.c_str());
}

// 🌟 核心防御 3：僚机必须校验频道号，绝对不能听错其他长机的基底频道
void basisCb(const geometry_msgs::PoseArray::ConstPtr& msg, int topic_leader_id) {
    if (current_role == 2 && my_leader_id == topic_leader_id) { 
        current_basis = *msg; 
        has_basis = true; 
    } 
}

void cmdCb(const std_msgs::String::ConstPtr& msg) { 
    std::string cmd = msg->data; 
    if (cmd == "TAKEOFF") { sys_cmd = cmd; is_taking_off = true; } 
    else if (cmd == "LAND" || cmd == "SWITCH_QGC") { sys_cmd = cmd; } 
    else if (cmd.find("TRAJ_") != std::string::npos) { traj_cmd = cmd; sys_cmd = "FLYING"; traj_timer = 0.0; }
}

void formCb(const std_msgs::Int32::ConstPtr& msg) {
    // 兼容旧版地面站；一旦收到本机专属配置，就不再受全局话题干扰。
    if (has_local_formation_config) return;
    formation_type = msg->data;
    is_reorganizing = true;
    reorg_timer = 0.0;
}

void formationConfigCb(const std_msgs::String::ConstPtr& msg) {
    try {
        const size_t separator = msg->data.find(':');
        if (separator == std::string::npos) {
            throw std::invalid_argument("expected '<type>:<spacing>'");
        }

        size_t type_consumed = 0;
        size_t spacing_consumed = 0;
        const std::string type_text = msg->data.substr(0, separator);
        const std::string spacing_text = msg->data.substr(separator + 1);
        const int new_type = std::stoi(type_text, &type_consumed);
        const double new_spacing = std::stod(spacing_text, &spacing_consumed);
        if (type_consumed != type_text.size()
            || spacing_consumed != spacing_text.size()
            || !((new_type >= 0 && new_type <= 5) || new_type == 99)
            || !std::isfinite(new_spacing)
            || new_spacing < 1.0
            || new_spacing > 100.0) {
            throw std::invalid_argument("type or spacing is outside the supported range");
        }

        formation_type = new_type;
        formation_spacing = new_spacing;
        has_local_formation_config = true;
        is_reorganizing = true;
        reorg_timer = 0.0;
        ROS_INFO(
            "UAV %d: local formation config type=%d spacing=%.2f m (%s controller).",
            global_id,
            formation_type,
            formation_spacing,
            has_valid_formation_matrix() ? "AFFINE" :
                (is_pid_formation() ? "PX4+PID" : "CUSTOM"));
    } catch (const std::exception& e) {
        ROS_ERROR(
            "UAV %d: rejected formation config '%s': %s",
            global_id,
            msg->data.c_str(),
            e.what());
    }
}

mavros_msgs::State current_state; 
void stateCb(const mavros_msgs::State::ConstPtr& msg) { current_state = *msg; }

bool setPX4Param(ros::ServiceClient& client, const std::string& param_id, double value) {
    mavros_msgs::ParamSet srv; srv.request.param_id = param_id; srv.request.value.real = value; 
    return client.call(srv) ? srv.response.success : false;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "aco_swarm_agent_node"); 
    ros::NodeHandle nh_private("~"); 
    ros::NodeHandle nh_global; 
    bool configure_legacy_px4_params = false;
    
    nh_private.param<int>("uav_count", total_uavs, DEFAULT_UAV_COUNT);
    nh_private.param<int>("uav_id", global_id, 0);
    nh_global.param<double>("/aco_swarm_spawn_spacing", spawn_spacing, 10.0);
    nh_private.param<double>("pid_kp", pid_kp, 0.25);
    nh_private.param<double>("pid_ki", pid_ki, 0.01);
    nh_private.param<double>("pid_kd", pid_kd, 0.12);
    nh_private.param<double>("pid_integral_limit", pid_integral_limit, 2.0);
    nh_private.param<double>("pid_max_xy_velocity", pid_max_xy_velocity, 1.5);
    nh_private.param<double>("pid_filter_gain", pid_filter_gain, 0.10);
    nh_private.param<double>("altitude_kp", altitude_kp, 0.8);
    nh_private.param<double>("max_vertical_speed", max_vertical_speed, 2.5);
    nh_private.param<double>("takeoff_altitude", takeoff_altitude, 50.0);
    nh_private.param<bool>(
        "configure_legacy_px4_params",
        configure_legacy_px4_params,
        false);
    nh_private.param<double>(
        "task_waypoint_tolerance", task_waypoint_tolerance, 2.0);
    nh_private.param<double>(
        "formation_blend_start_altitude",
        formation_blend_start_altitude,
        8.0);
    nh_private.param<double>(
        "formation_blend_end_altitude",
        formation_blend_end_altitude,
        45.0);
    if (total_uavs < 1) {
        ROS_FATAL("Invalid ~uav_count=%d. The value must be greater than zero.", total_uavs);
        return 2;
    }
    if (!std::isfinite(spawn_spacing) || spawn_spacing <= 0.0) {
        ROS_FATAL("Invalid /aco_swarm_spawn_spacing=%.3f.", spawn_spacing);
        return 2;
    }
    if (!std::isfinite(takeoff_altitude)
        || takeoff_altitude < 5.0
        || !std::isfinite(formation_blend_start_altitude)
        || !std::isfinite(formation_blend_end_altitude)
        || formation_blend_start_altitude < 0.0
        || formation_blend_start_altitude >= formation_blend_end_altitude
        || formation_blend_end_altitude > takeoff_altitude) {
        ROS_FATAL(
            "Invalid takeoff profile: altitude=%.1f, blend_start=%.1f, blend_end=%.1f.",
            takeoff_altitude,
            formation_blend_start_altitude,
            formation_blend_end_altitude);
        return 2;
    }
    if (!std::isfinite(task_waypoint_tolerance)
        || task_waypoint_tolerance <= 0.0) {
        ROS_FATAL("Invalid ~task_waypoint_tolerance=%.3f; it must be positive.",
                  task_waypoint_tolerance);
        return 2;
    }
    if (!valid_uav_id(global_id)) {
        ROS_FATAL("Invalid ~uav_id=%d for ~uav_count=%d. Supported ID range is 0..%d.",
                  global_id, total_uavs, total_uavs - 1);
        return 2;
    }
    initialize_cluster_layout();
    if (!initialize_stress_matrices()) {
        return 3;
    }

    uav_poses.resize(total_uavs);
    uav_vels.resize(total_uavs);
    pose_received.assign(total_uavs, false);

    const int local_cluster_count = get_cluster_member_count(global_id);
    if (local_cluster_count < 3) {
        ROS_WARN("UAV %d belongs to a %d-UAV tail cluster. Full 2D affine control "
                 "requires at least three non-collinear basis nodes.",
                 global_id, local_cluster_count);
    }
    for (size_t index = 0; index + 1 < cluster_offsets.size(); ++index) {
        ROS_INFO("Affine cluster %zu: UAV IDs %d..%d (%d members).",
                 index,
                 cluster_offsets[index],
                 cluster_offsets[index + 1] - 1,
                 cluster_offsets[index + 1] - cluster_offsets[index]);
    }

    std::string uav_ns = "/plane_" + std::to_string(global_id);

    ros::Publisher virtual_center_pub = nh_global.advertise<geometry_msgs::PoseStamped>("/swarm/virtual_center_" + std::to_string(global_id), 10); 
    
    // 🌟 长机专属基底频道
    ros::Publisher affine_basis_pub = nh_global.advertise<geometry_msgs::PoseArray>("/swarm/affine_basis_" + std::to_string(global_id), 10); 
    
    ros::Publisher raw_pos_pub = nh_global.advertise<mavros_msgs::PositionTarget>(uav_ns + "/mavros/setpoint_raw/local", 10); 
    ros::Publisher task_pos_pub = nh_global.advertise<geometry_msgs::PoseStamped>(
        uav_ns + "/mavros/setpoint_position/local", 10);
    sys_cmd_pub = nh_global.advertise<std_msgs::String>("/gcs/system_cmd", 10); 
    
    ros::Subscriber role_sub = nh_global.subscribe(uav_ns + "/set_role", 10, roleCb);
    ros::Subscriber route_sub = nh_global.subscribe(uav_ns + "/route_path", 10, routePathCb); 
    ros::Subscriber task_path_sub = nh_global.subscribe(
        "/uav" + std::to_string(global_id) + "/task_path", 1, taskPathCb);
    ros::Subscriber formation_config_sub =
        nh_global.subscribe(uav_ns + "/formation_config", 10, formationConfigCb);
    
    // 🌟 僚机监听所有频道，靠回调函数里的 ID 过滤
    std::vector<ros::Subscriber> basis_subs;
    basis_subs.reserve(total_uavs);
    for (int i = 0; i < total_uavs; ++i) {
        basis_subs.push_back(nh_global.subscribe<geometry_msgs::PoseArray>(
            "/swarm/affine_basis_" + std::to_string(i), 10, boost::bind(&basisCb, _1, i)));
    }
    
    ros::Subscriber cmd_sub = nh_global.subscribe("/gcs/system_cmd", 10, cmdCb); 
    ros::Subscriber form_sub = nh_global.subscribe("/gcs/formation_cmd", 10, formCb); 
    ros::Subscriber state_sub = nh_global.subscribe(uav_ns + "/mavros/state", 10, stateCb); 
    
    // 只监听本次实际存在的 UAV。
    std::vector<ros::Subscriber> pose_subs;
    std::vector<ros::Subscriber> vel_subs;
    pose_subs.reserve(total_uavs);
    vel_subs.reserve(total_uavs);
    for (int i = 0; i < total_uavs; ++i) {
        pose_subs.push_back(nh_global.subscribe<geometry_msgs::PoseStamped>(
            "/plane_" + std::to_string(i) + "/mavros/local_position/pose",
            10, boost::bind(&poseCb, _1, i)));
        vel_subs.push_back(nh_global.subscribe<geometry_msgs::TwistStamped>(
            "/plane_" + std::to_string(i) + "/mavros/local_position/velocity_local",
            10, boost::bind(&velCb, _1, i)));
    }

    ros::ServiceClient arming_client = nh_global.serviceClient<mavros_msgs::CommandBool>(uav_ns + "/mavros/cmd/arming"); 
    ros::ServiceClient set_mode_client = nh_global.serviceClient<mavros_msgs::SetMode>(uav_ns + "/mavros/set_mode"); 
    ros::ServiceClient vtol_client = nh_global.serviceClient<mavros_msgs::CommandVtolTransition>(uav_ns + "/mavros/cmd/vtol_transition"); 
    ros::ServiceClient param_client = nh_global.serviceClient<mavros_msgs::ParamSet>(uav_ns + "/mavros/param/set"); 

    ros::Rate rate(20.0); 
    
    double spawn_x = 0.0, spawn_y = 0.0; get_spawn_pos(global_id, spawn_x, spawn_y);
    geometry_msgs::PoseStamped v_center; v_center.pose.position.x = spawn_x; v_center.pose.position.y = spawn_y; v_center.pose.position.z = takeoff_altitude; v_center.pose.orientation.w = 1.0; 

    // PX4 airframes expose different parameter sets.  Keep the old overrides
    // available as an opt-in compatibility mode, but use each airframe's
    // defaults for the normal ACO task path so missing legacy MPC parameters do
    // not cause an endless retry loop.
    bool is_ready = false;
    bool params_configured = !configure_legacy_px4_params;
    bool is_vtol_fw = false; 
    double t = 0.0, current_yaw = 0.0, current_speed = 0.0, filtered_stress = 0.0; 
    double current_bx[3] = {0.0, -15.0, -15.0}, current_by[3] = {0.0, 15.0, -15.0};
    double last_lx = v_center.pose.position.x, last_ly = v_center.pose.position.y, last_lz = takeoff_altitude;
    double filtered_vx = 0.0, filtered_vy = 0.0, filtered_vz = 0.0; 
    double pid_integral_x = 0.0, pid_integral_y = 0.0;
    double filtered_pid_vx = 0.0, filtered_pid_vy = 0.0;
    bool setpoint_history_initialized = false;

    ros::Time last_srv_time = ros::Time::now(), last_loop_time = ros::Time::now(), connected_time = ros::Time::now(); 

    ROS_INFO("UAV %d: Swarm Agent initialized for %d UAVs (%d max per formation cluster).",
             global_id, total_uavs, MAX_CLUSTER_SIZE);
    ROS_INFO("UAV %d: Awaiting role assignment...", global_id);

    while(ros::ok()) { 
        ros::Time current_time = ros::Time::now(); 
        double real_dt = std::min(std::max((current_time - last_loop_time).toSec(), 0.001), 0.1);
        last_loop_time = current_time; 

        if (!is_ready && current_state.connected && current_state.mode != "UNKNOWN") { 
            is_ready = true; connected_time = ros::Time::now(); 
        }

        if (is_ready && !params_configured && (ros::Time::now() - connected_time).toSec() > 3.0) {
            bool success = setPX4Param(param_client, "MIS_TAKEOFF_ALT", takeoff_altitude); 
            setPX4Param(param_client, "MPC_TKO_SPEED", 5.0); setPX4Param(param_client, "MPC_Z_VEL_MAX_UP", 8.0); setPX4Param(param_client, "MPC_XY_VEL_MAX", 20.0); setPX4Param(param_client, "CBRK_AIRSPD_CHK", 162128); setPX4Param(param_client, "COM_ARM_ARSP_EN", 0); 
            if (success) { params_configured = true; } else { connected_time = ros::Time::now() - ros::Duration(1.0); }
        }

        mavros_msgs::PositionTarget pt; 
        pt.header.stamp = ros::Time::now(); 
        pt.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED; 
        pt.type_mask =
            mavros_msgs::PositionTarget::IGNORE_AFX
          | mavros_msgs::PositionTarget::IGNORE_AFY
          | mavros_msgs::PositionTarget::IGNORE_AFZ
          | mavros_msgs::PositionTarget::IGNORE_YAW_RATE;

        if (current_role == 0) {
            pt.position = uav_actual_pose.pose.position;
            pt.yaw = current_yaw;
        } 
        else if (current_role == 1) {
            if (sys_cmd == "TAKEOFF" && is_taking_off && uav_actual_pose.pose.position.z > 45.0) {
                is_taking_off = false; traj_cmd = (route_queue.empty()) ? "TRAJ_HOVER" : "TRAJ_WAYPOINT"; sys_cmd = "FLYING"; 
            }
            
            if (current_role == 1) {
                double raw_stress = 0.0; 
                if (has_valid_formation_matrix()) {
                    const int member_count = get_formation_member_count(global_id);
                    const StressMatrix* omega =
                        get_stress_matrix(formation_type, member_count);
                    bool all_poses_ready = (omega != nullptr);
                    for (int logical = 0; logical < member_count && all_poses_ready; ++logical) {
                        const int physical = get_physical_id(logical, global_id);
                        all_poses_ready = physical >= 0 && pose_received[physical];
                    }

                    if (all_poses_ready) {
                        for (int log_i = 0; log_i < member_count; ++log_i) {
                            double sum_x = 0.0, sum_y = 0.0;
                            for (int log_j = 0; log_j < member_count; ++log_j) {
                                const int phys_j = get_physical_id(log_j, global_id);
                                double spawn_jx = 0.0, spawn_jy = 0.0;
                                get_spawn_pos(phys_j, spawn_jx, spawn_jy);
                                const double pos_jx =
                                    uav_poses[phys_j].pose.position.x + spawn_jx;
                                const double pos_jy =
                                    uav_poses[phys_j].pose.position.y + spawn_jy;
                                sum_x += (*omega)[log_i][log_j] * pos_jx;
                                sum_y += (*omega)[log_i][log_j] * pos_jy;
                            }
                            raw_stress += sqrt(sum_x * sum_x + sum_y * sum_y);
                        }
                    }
                }
                filtered_stress = 0.95 * filtered_stress + 0.05 * raw_stress;
            } else {
                filtered_stress = 0.0; 
            }

            double target_speed = (traj_cmd == "TRAJ_HOVER") ? 0.0 : std::max(3.0, 5.5 - filtered_stress * 0.15);
            if (current_speed < target_speed) current_speed = std::min(current_speed + 2.0*real_dt, target_speed);
            else current_speed = std::max(current_speed - 2.0*real_dt, target_speed);

            if (sys_cmd == "FLYING" || sys_cmd == "TAKEOFF") {
                if (sys_cmd == "FLYING") t += real_dt; double move_vx = 0.0, move_vy = 0.0;
                
                if (traj_cmd == "TRAJ_CIRCLE") { current_yaw += 0.08 * real_dt; move_vx = current_speed * cos(current_yaw); move_vy = current_speed * sin(current_yaw); }
                else if (traj_cmd == "TRAJ_STRAIGHT") { move_vx = current_speed * cos(current_yaw); move_vy = current_speed * sin(current_yaw); }
                else if (traj_cmd == "TRAJ_EIGHT") { current_yaw += 0.1 * sin(0.04 * t) * real_dt; move_vx = current_speed * cos(current_yaw); move_vy = current_speed * sin(current_yaw); }
                else if (traj_cmd == "TRAJ_WAYPOINT") {
                    double dx = target_wp.x - v_center.pose.position.x, dy = target_wp.y - v_center.pose.position.y, dz = target_wp.z - v_center.pose.position.z;
                    if (sqrt(dx*dx + dy*dy + dz*dz) > 2.0) {
                        if (sqrt(dx*dx + dy*dy) > 0.5) { double target_yaw = atan2(dy, dx), yaw_err = target_yaw - current_yaw; while (yaw_err > M_PI) yaw_err -= 2.*M_PI; while (yaw_err < -M_PI) yaw_err += 2.*M_PI; current_yaw += 1.0 * yaw_err * real_dt; move_vx = current_speed * cos(target_yaw); move_vy = current_speed * sin(target_yaw); }
                        if (fabs(dz) > 0.5) v_center.pose.position.z += ((dz < 0.0)?-1.0:1.0) * std::min(2.0, fabs(dz)) * real_dt;
                    } else {
                        if (route_queue.size() > 1) { route_queue.erase(route_queue.begin()); target_wp = route_queue.front(); }
                        else { route_queue.clear(); traj_cmd = "TRAJ_HOVER"; }
                    }
                }
                v_center.pose.position.x += move_vx * real_dt; v_center.pose.position.y += move_vy * real_dt;
                v_center.pose.orientation.w = cos(current_yaw * 0.5); v_center.pose.orientation.z = sin(current_yaw * 0.5);
            }

            geometry_msgs::PoseArray basis_msg; basis_msg.header.stamp = ros::Time::now(); basis_msg.header.frame_id = (is_reorganizing?"RESHAPE":"STABLE") + std::string(is_vtol_fw?"_FW":"_MC");
            const int cluster_index = get_cluster_index(global_id);
            double offset_uav = -45.0 * cluster_index;
            double target_bx[3] = {0.0 + offset_uav, -15.0 + offset_uav, -15.0 + offset_uav}, target_by[3] = {0.0, 15.0, -15.0};
            if (formation_type == 1) { target_bx[1] = 0.0+offset_uav; target_by[1] = 20.0; target_bx[2] = 0.0+offset_uav; target_by[2] = -20.0; }

            for (int i = 0; i < 3; i++) {
                current_bx[i] += 1.5 * real_dt * (target_bx[i] - current_bx[i]); current_by[i] += 1.5 * real_dt * (target_by[i] - current_by[i]);
                double r_bx = current_bx[i] * cos(current_yaw) - current_by[i] * sin(current_yaw); double r_by = current_bx[i] * sin(current_yaw) + current_by[i] * cos(current_yaw);
                geometry_msgs::Pose p; p.position.x = v_center.pose.position.x + r_bx; p.position.y = v_center.pose.position.y + r_by; p.position.z = v_center.pose.position.z; p.orientation = v_center.pose.orientation; basis_msg.poses.push_back(p);
            }
            
            if (current_role == 1 && has_valid_formation_matrix()) affine_basis_pub.publish(basis_msg);
            
            virtual_center_pub.publish(v_center);
            pt.position.x = basis_msg.poses[0].position.x - spawn_x;
            pt.position.y = basis_msg.poses[0].position.y - spawn_y;
            pt.position.z = basis_msg.poses[0].position.z;
            pt.yaw = current_yaw;
        } 
        else if (current_role == 2) {
            double target_gx = 0.0, target_gy = 0.0, target_gz = takeoff_altitude;
            double target_yaw = pt.yaw;
            const int my_log_id = get_logical_id(global_id, my_leader_id);
            const bool affine_target_ready = has_basis
                && compute_affine_target(my_log_id, my_leader_id, target_gx, target_gy);
            const bool pid_target_ready = !affine_target_ready
                && compute_pid_formation_target(
                    my_log_id,
                    my_leader_id,
                    target_gx,
                    target_gy,
                    target_gz,
                    target_yaw);

            if (affine_target_ready) {
                target_gz = current_basis.poses[0].position.z;
                auto q = current_basis.poses[0].orientation; pt.yaw = atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z));
            } else if (pid_target_ready) {
                pt.yaw = target_yaw;
            } else if (!pid_target_ready) {
                double leader_x = uav_poses[my_leader_id].pose.position.x, leader_y = uav_poses[my_leader_id].pose.position.y;
                auto q = uav_poses[my_leader_id].pose.orientation; double l_yaw = atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z));
                double ox, oy; get_spawn_pos(global_id, ox, oy);
                double l_ox, l_oy; get_spawn_pos(my_leader_id, l_ox, l_oy); ox -= l_ox; oy -= l_oy; 
                target_gx = leader_x + l_ox + ox * cos(l_yaw) - oy * sin(l_yaw);
                target_gy = leader_y + l_oy + ox * sin(l_yaw) + oy * cos(l_yaw);
                target_gz = uav_poses[my_leader_id].pose.position.z; pt.yaw = l_yaw;
            }

            // 起飞阶段先在各自出生点垂直拉开安全高度，再平滑展开队形。
            // 这能避免四机编队最外侧节点（例如 UAV-8）在贴地爬升时一次
            // 横穿数十米，也不会与另一编队争抢同一片低空空间。
            if (sys_cmd == "TAKEOFF") {
                const double blend =
                    takeoff_formation_blend(uav_actual_pose.pose.position.z);
                target_gx = spawn_x + blend * (target_gx - spawn_x);
                target_gy = spawn_y + blend * (target_gy - spawn_y);
                target_gz = takeoff_altitude;
            }

            pt.position.x = target_gx - spawn_x; pt.position.y = target_gy - spawn_y; pt.position.z = target_gz;

            double rep_x = 0.0, rep_y = 0.0;
            double w_x = uav_actual_pose.pose.position.x + spawn_x, w_y = uav_actual_pose.pose.position.y + spawn_y, w_z = uav_actual_pose.pose.position.z;
            for (int i = 0; i < total_uavs; ++i) {
                if (i == global_id || !pose_received[i] || uav_poses[i].pose.position.z < 5.0) continue; double ox, oy; get_spawn_pos(i, ox, oy);
                double dx = w_x - (uav_poses[i].pose.position.x + ox), dy = w_y - (uav_poses[i].pose.position.y + oy), dz = w_z - uav_poses[i].pose.position.z, d = sqrt(dx*dx + dy*dy + dz*dz);
                if (d > 0.1 && d < 5.0) { double f = 15.0 * (1.0/d - 1.0/5.0) / (d*d); rep_x += f*(dx/d); rep_y += f*(dy/d); }
            }
            double r_mag = sqrt(rep_x*rep_x + rep_y*rep_y); if (r_mag > 1.5) { rep_x = (rep_x/r_mag)*1.5; rep_y = (rep_y/r_mag)*1.5; }
            global_rep_x = 0.8*global_rep_x + 0.2*rep_x; global_rep_y = 0.8*global_rep_y + 0.2*rep_y;
        }

        if (sys_cmd != "SWITCH_QGC" && sys_cmd != "LAND") {
            if (!setpoint_history_initialized) {
                last_lx = pt.position.x;
                last_ly = pt.position.y;
                last_lz = pt.position.z;
                setpoint_history_initialized = true;
            }

            const double raw_target_vx = std::max(-12.0, std::min(12.0, (pt.position.x - last_lx) / real_dt));
            const double raw_target_vy = std::max(-12.0, std::min(12.0, (pt.position.y - last_ly) / real_dt));
            const double raw_target_vz = std::max(-3.0, std::min(3.0, (pt.position.z - last_lz) / real_dt));
            filtered_vx = 0.8 * filtered_vx + 0.2 * raw_target_vx;
            filtered_vy = 0.8 * filtered_vy + 0.2 * raw_target_vy;
            filtered_vz = 0.8 * filtered_vz + 0.2 * raw_target_vz;
            pt.velocity.x = filtered_vx;
            pt.velocity.y = filtered_vy;
            pt.velocity.z = filtered_vz;

            if (current_role == 2 && is_pid_formation()) {
                // 模式 4/5：PX4 位置环接收连续的位置目标，PID 仅提供限幅速度前馈。
                // 小误差区停止积分并缓慢泄放，避免积分与 PX4 位置环相互拉扯。
                const double raw_error_x =
                    pt.position.x - uav_actual_pose.pose.position.x;
                const double raw_error_y =
                    pt.position.y - uav_actual_pose.pose.position.y;
                const double error_x =
                    (std::abs(raw_error_x) > 0.3) ? raw_error_x : 0.0;
                const double error_y =
                    (std::abs(raw_error_y) > 0.3) ? raw_error_y : 0.0;

                if (error_x == 0.0) {
                    pid_integral_x *= 0.95;
                } else {
                    pid_integral_x += error_x * real_dt;
                }
                if (error_y == 0.0) {
                    pid_integral_y *= 0.95;
                } else {
                    pid_integral_y += error_y * real_dt;
                }
                pid_integral_x = std::max(
                    -pid_integral_limit,
                    std::min(pid_integral_limit, pid_integral_x));
                pid_integral_y = std::max(
                    -pid_integral_limit,
                    std::min(pid_integral_limit, pid_integral_y));

                const double velocity_error_x =
                    filtered_vx - uav_vels[global_id].twist.linear.x;
                const double velocity_error_y =
                    filtered_vy - uav_vels[global_id].twist.linear.y;
                double correction_x =
                    pid_kp * error_x
                    + pid_ki * pid_integral_x
                    + pid_kd * velocity_error_x
                    + global_rep_x;
                double correction_y =
                    pid_kp * error_y
                    + pid_ki * pid_integral_y
                    + pid_kd * velocity_error_y
                    + global_rep_y;
                const double correction_mag =
                    sqrt(correction_x * correction_x + correction_y * correction_y);
                if (correction_mag > pid_max_xy_velocity) {
                    correction_x =
                        (correction_x / correction_mag) * pid_max_xy_velocity;
                    correction_y =
                        (correction_y / correction_mag) * pid_max_xy_velocity;
                }

                const double filter_gain =
                    std::max(0.01, std::min(1.0, pid_filter_gain));
                filtered_pid_vx =
                    (1.0 - filter_gain) * filtered_pid_vx
                    + filter_gain * correction_x;
                filtered_pid_vy =
                    (1.0 - filter_gain) * filtered_pid_vy
                    + filter_gain * correction_y;
                pt.velocity.x = filtered_vx + filtered_pid_vx;
                pt.velocity.y = filtered_vy + filtered_pid_vy;

                ROS_INFO_THROTTLE(
                    2.0,
                    "UAV %d PX4+PID mode=%d: leader=%d target=(%.1f,%.1f,%.1f) "
                    "error=(%.2f,%.2f) velocity_correction=(%.2f,%.2f)",
                    global_id, formation_type,
                    my_leader_id,
                    pt.position.x, pt.position.y, pt.position.z,
                    raw_error_x, raw_error_y,
                    filtered_pid_vx, filtered_pid_vy);
            } else if (current_role == 2) {
                // Formation 0~3 是独立的纯仿射编队：
                // 只发布应力矩阵目标及其速度前馈，不叠加本 PID。
                pid_integral_x = 0.0;
                pid_integral_y = 0.0;
                filtered_pid_vx = 0.0;
                filtered_pid_vy = 0.0;
            } else {
                pid_integral_x = 0.0;
                pid_integral_y = 0.0;
                filtered_pid_vx = 0.0;
                filtered_pid_vy = 0.0;
                global_rep_x = 0.0;
                global_rep_y = 0.0;
            }

            if (current_role == 2) {
                const double altitude_error =
                    pt.position.z - uav_actual_pose.pose.position.z;
                pt.velocity.z = std::max(
                    -max_vertical_speed,
                    std::min(
                        max_vertical_speed,
                        filtered_vz + altitude_kp * altitude_error));
            }

            last_lx = pt.position.x; last_ly = pt.position.y; last_lz = pt.position.z; 
            
            if (current_role != 2) {
                double ex = pt.position.x - uav_actual_pose.pose.position.x, ey = pt.position.y - uav_actual_pose.pose.position.y, ez = pt.position.z - uav_actual_pose.pose.position.z;
                double cx = 0.1*ex, cy = 0.1*ey, cz = 0.1*ez; double cm = sqrt(cx*cx + cy*cy + cz*cz); if (cm > 1.5) { cx=(cx/cm)*1.5; cy=(cy/cm)*1.5; cz=(cz/cm)*1.5; }
                pt.velocity.x += cx; pt.velocity.y += cy; pt.velocity.z += cz;
            }
            if (task_mode_active) {
                double task_spawn_x = 0.0, task_spawn_y = 0.0;
                get_spawn_pos(global_id, task_spawn_x, task_spawn_y);

                const geometry_msgs::PoseStamped& waypoint =
                    task_path.poses[task_waypoint_index];
                geometry_msgs::PoseStamped local_setpoint = waypoint;
                local_setpoint.header.stamp = ros::Time::now();
                local_setpoint.header.frame_id = "map";
                if (task_path.header.frame_id == "map") {
                    local_setpoint.pose.position.x -= task_spawn_x;
                    local_setpoint.pose.position.y -= task_spawn_y;
                }
                const geometry_msgs::Quaternion& orientation =
                    local_setpoint.pose.orientation;
                const double quaternion_norm =
                    orientation.x * orientation.x
                    + orientation.y * orientation.y
                    + orientation.z * orientation.z
                    + orientation.w * orientation.w;
                if (quaternion_norm < 1e-12) {
                    local_setpoint.pose.orientation.w = 1.0;
                }

                const double task_dx = local_setpoint.pose.position.x
                    - uav_actual_pose.pose.position.x;
                const double task_dy = local_setpoint.pose.position.y
                    - uav_actual_pose.pose.position.y;
                const double task_dz = local_setpoint.pose.position.z
                    - uav_actual_pose.pose.position.z;
                const double task_distance = std::sqrt(
                    task_dx * task_dx + task_dy * task_dy + task_dz * task_dz);
                if (task_distance <= task_waypoint_tolerance
                    && task_waypoint_index + 1 < task_path.poses.size()) {
                    ++task_waypoint_index;
                    ROS_INFO("UAV %d: advancing to ACO waypoint %zu/%zu.",
                             global_id, task_waypoint_index + 1,
                             task_path.poses.size());
                } else if (task_distance <= task_waypoint_tolerance
                           && !task_completed) {
                    task_completed = true;
                    ROS_INFO("UAV %d: ACO task complete; holding final waypoint.",
                             global_id);
                }
                task_pos_pub.publish(local_setpoint);
            } else {
                raw_pos_pub.publish(pt);
            }
        }

        int d_vtol = is_vtol_fw ? 4 : 3; 
        if (sys_cmd == "TAKEOFF" || sys_cmd == "LAND") d_vtol = 3; 
        else if (sys_cmd == "FLYING") d_vtol = (current_speed > 12.0) ? 4 : 3;

        if (ros::Time::now() - last_srv_time > ros::Duration(0.5)) {
            bool srv = false;
            if ((task_mode_active || current_role != 0)
                && (sys_cmd == "TAKEOFF" || sys_cmd == "FLYING" || sys_cmd == "SWITCH_QGC")) {
                if (!current_state.armed) { mavros_msgs::CommandBool arm; arm.request.value = true; arming_client.call(arm); srv = true; } 
                else if (current_state.mode != "OFFBOARD") { mavros_msgs::SetMode mode; mode.request.custom_mode = "OFFBOARD"; set_mode_client.call(mode); srv = true; }
            } else if (sys_cmd == "LAND" && current_state.mode != "AUTO.LAND" && !is_vtol_fw) { mavros_msgs::SetMode mode; mode.request.custom_mode = "AUTO.LAND"; set_mode_client.call(mode); srv = true; }
            if (!srv && ((d_vtol == 4 && !is_vtol_fw) || (d_vtol == 3 && is_vtol_fw))) { mavros_msgs::CommandVtolTransition v; v.request.state = d_vtol; if (vtol_client.call(v)) is_vtol_fw = (d_vtol == 4); srv = true; }
            if (srv) last_srv_time = ros::Time::now(); 
        }

        ros::spinOnce(); rate.sleep(); 
    }
    return 0; 
}
