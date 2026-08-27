#include <ros/ros.h> 
#include <geometry_msgs/PoseStamped.h> 
#include <geometry_msgs/Point.h> 
#include <geometry_msgs/PoseArray.h> 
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
#include <boost/bind.hpp> 

// =======================================================
// 全域状态变量与 9 机集群编队扩容
// =======================================================
int global_id = 0;                      
std::string sys_cmd = "";               
std::string traj_cmd = "TRAJ_HOVER";    
bool is_taking_off = false;             
bool is_reorganizing = false;           
double traj_timer = 0.0;                
double reorg_timer = 0.0;               
geometry_msgs::Point target_wp;         

// 航线连续执行弹仓队列
std::vector<geometry_msgs::Point> route_queue; 

int formation_type = 0;                 
ros::Publisher sys_cmd_pub;             
geometry_msgs::PoseStamped leader_actual_pose; 

// 绝对坐标系基底追踪变量
bool use_custom_basis = false;          
double custom_wp_x0 = 0.0, custom_wp_y0 = 0.0; 
double custom_wp_x1 = 0.0, custom_wp_y1 = 0.0; 
double custom_wp_x2 = 0.0, custom_wp_y2 = 0.0; 

// 4种阵型的全耦合拉普拉斯应力矩阵 (完整保留版，0~5号机专用)
double Omega[4][6][6] = {
    { // Formation 0 (倒V字形)
        {-3.0,  3.0,  3.0, -1.0, -1.0, -1.0},
        { 3.0, -5.0, -1.0,  2.0,  1.0,  0.0},
        { 3.0, -1.0, -5.0,  0.0,  1.0,  2.0},
        {-1.0,  2.0,  0.0, -1.0,  0.0,  0.0},
        {-1.0,  1.0,  1.0,  0.0, -1.0,  0.0},
        {-1.0,  0.0,  2.0,  0.0,  0.0, -1.0}
    },
    { // Formation 1 (一字形)
        {-6.0,  8.0,  2.0, -1.0, -1.0, -2.0},
        { 8.0,-13.0,  0.0,  2.0,  0.0,  3.0},
        { 2.0,  0.0, -4.0,  0.0,  2.0,  0.0},
        {-1.0,  2.0,  0.0, -1.0,  0.0,  0.0},
        {-1.0,  0.0,  2.0,  0.0, -1.0,  0.0},
        {-2.0,  3.0,  0.0,  0.0,  0.0, -1.0}
    },
    { // Formation 2 (菱形结构)
        {-9.0, 12.0, -8.0,  1.0,  2.0,  2.0},
        {12.0,-17.0, 12.0, -2.0, -3.0, -2.0},
        {-8.0, 12.0, -9.0,  2.0,  2.0,  1.0},
        { 1.0, -2.0,  2.0, -1.0,  0.0,  0.0},
        { 2.0, -3.0,  2.0,  0.0, -1.0,  0.0},
        { 2.0, -2.0,  1.0,  0.0,  0.0, -1.0}
    },
    { // Formation 3 (斜梯队形)
        {-9.0, 12.0,-12.0,  9.0,  0.0,  0.0},
        {12.0,-33.0, 48.0,-12.0, -3.0,-12.0},
        {-12.0, 48.0,-81.0, 12.0, 12.0, 21.0},
        { 9.0,-12.0, 12.0, -9.0,  0.0,  0.0},
        { 0.0, -3.0, 12.0,  0.0, -9.0,  0.0},
        { 0.0,-12.0, 21.0,  0.0,  0.0, -9.0}
    }
};

// 获取所有 9 架无人机的初始出生点
void get_spawn_pos(int id, double &sx, double &sy) {
    if (id == 1) { sx = -15.0; sy = 15.0; } 
    else if (id == 2) { sx = -15.0; sy = -15.0; } 
    else if (id == 3) { sx = -30.0; sy = 30.0; } 
    else if (id == 4) { sx = -30.0; sy = 0.0; } 
    else if (id == 5) { sx = -30.0; sy = -30.0; } 
    else if (id == 6) { sx = -45.0; sy = 0.0; }    
    else if (id == 7) { sx = -60.0; sy = 15.0; }   
    else if (id == 8) { sx = -60.0; sy = -15.0; }  
    else { sx = 0.0; sy = 0.0; } 
}

// 9 维全状态位姿监控
geometry_msgs::PoseStamped uav_poses[9]; 

void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg, int index) { 
    if (index >= 0 && index < 9) {
        uav_poses[index] = *msg; 
        if (index == global_id) leader_actual_pose = *msg; 
    }
}

// 接收高级三指针绝对基底点
void multiWpCb(const geometry_msgs::PoseArray::ConstPtr& msg) { 
    if(msg->poses.size() >= 3) { 
        target_wp.x = msg->poses[0].position.x; 
        target_wp.y = msg->poses[0].position.y;
        target_wp.z = msg->poses[0].position.z;

        custom_wp_x0 = msg->poses[0].position.x; custom_wp_y0 = msg->poses[0].position.y; 
        custom_wp_x1 = msg->poses[1].position.x; custom_wp_y1 = msg->poses[1].position.y; 
        custom_wp_x2 = msg->poses[2].position.x; custom_wp_y2 = msg->poses[2].position.y; 

        use_custom_basis = true; 
        is_reorganizing = true;  
        reorg_timer = 0.0;       
        traj_cmd = "TRAJ_WAYPOINT"; 
        sys_cmd = "FLYING";      
        
        std_msgs::String broadcast_msg; 
        broadcast_msg.data = "FLYING"; 
        sys_cmd_pub.publish(broadcast_msg); 
        ROS_INFO("UAV %d: Absolute Basis Received. Executing Affine Reconfiguration.", global_id);
    }
}

// ================= [核心] 定向专属通讯航线接收 =================
void routePathCb(const geometry_msgs::PoseArray::ConstPtr& msg) {
    if(msg->poses.empty()) return;
    
    route_queue.clear(); 
    for(size_t i = 0; i < msg->poses.size(); i++) {
        route_queue.push_back(msg->poses[i].position);
    }
    
    target_wp = route_queue[0]; 
    traj_cmd = "TRAJ_WAYPOINT";
    sys_cmd = "FLYING";
    
    ROS_INFO("UAV %d: Dedicated Route Path Received! Total %lu waypoints loaded.", global_id, route_queue.size());

    std_msgs::String b_msg; 
    b_msg.data = "FLYING"; 
    sys_cmd_pub.publish(b_msg); 
}

// 基础形变变量
double global_scale_x = 1.0; 
double global_scale_y = 1.0; 
double global_offset_x = 0.0; 
double global_offset_y = 0.0; 
bool use_user_yaw = false; 
double user_target_yaw = 0.0; 

void cmdCb(const std_msgs::String::ConstPtr& msg) { 
    std::string cmd = msg->data; 
    if (cmd == "TAKEOFF") { 
        sys_cmd = cmd; 
        is_taking_off = true; 
        ROS_INFO("UAV %d: TAKEOFF CORE SIGNAL ACTIVATED.", global_id); 
    } else if (cmd == "LAND" || cmd == "SWITCH_QGC") { 
        sys_cmd = cmd; 
    } else if (cmd.find("TRAJ_") != std::string::npos) { 
        traj_cmd = cmd; 
        sys_cmd = "FLYING"; 
        traj_timer = 0.0; 
    }
}

void formCb(const std_msgs::Int32::ConstPtr& msg) { 
    if (formation_type != msg->data) { 
        formation_type = msg->data; 
        use_custom_basis = false; 
        is_reorganizing = true; 
        reorg_timer = 0.0; 
        sys_cmd = "FLYING"; 
        std_msgs::String broadcast_msg; 
        broadcast_msg.data = "FLYING"; 
        sys_cmd_pub.publish(broadcast_msg); 
    }
}

void affineCmdCb(const std_msgs::String::ConstPtr& msg) {
    std::string cmd = msg->data; 
    if (cmd == "RESHAPE_COMPLETE") { is_reorganizing = false; return; }
    
    if (cmd == "STRETCH_X_UP") { global_scale_x *= 1.1; } 
    else if (cmd == "STRETCH_X_DOWN") { global_scale_x *= 0.9; } 
    else if (cmd == "STRETCH_Y_UP") { global_scale_y *= 1.1; } 
    else if (cmd == "STRETCH_Y_DOWN") { global_scale_y *= 0.9; } 
    else if (cmd.find("SCALE_UNIFORM") != std::string::npos) { 
        try { double s = std::stod(cmd.substr(14)); global_scale_x *= s; global_scale_y *= s; } catch (...) {} 
    } else if (cmd.find("ROTATE") != std::string::npos) { 
        try { double deg = std::stod(cmd.substr(7)); user_target_yaw = deg * M_PI / 180.0; use_user_yaw = true; } catch (...) {} 
    } else if (cmd == "MOVE_F") { global_offset_x += 2.0; } 
    else if (cmd == "MOVE_B") { global_offset_x -= 2.0; } 
    else if (cmd == "MOVE_L") { global_offset_y -= 2.0; } 
    else if (cmd == "MOVE_R") { global_offset_y += 2.0; }
    
    is_reorganizing = true; 
    reorg_timer = 0.0; 
    sys_cmd = "FLYING"; 
    
    std_msgs::String broadcast_msg; 
    broadcast_msg.data = "FLYING"; 
    sys_cmd_pub.publish(broadcast_msg); 
}

mavros_msgs::State current_state; 
void stateCb(const mavros_msgs::State::ConstPtr& msg) { current_state = *msg; }

// ================= [核心] 防卡顿返回参数设置 =================
bool setPX4Param(ros::ServiceClient& client, const std::string& param_id, double value) {
    mavros_msgs::ParamSet srv; 
    srv.request.param_id = param_id; 
    srv.request.value.real = value; 
    return client.call(srv) ? srv.response.success : false;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "leader_control"); 
    
    // 私有句柄抓取专属机号 (默认是 0 号)
    ros::NodeHandle nh_private("~"); 
    ros::NodeHandle nh_global; 
    nh_private.param<int>("uav_id", global_id, 0);
    std::string uav_ns = "/plane_" + std::to_string(global_id);

    // 动态拼接发布话题
    ros::Publisher virtual_center_pub = nh_global.advertise<geometry_msgs::PoseStamped>("/swarm/virtual_center_" + std::to_string(global_id), 10); 
    ros::Publisher affine_basis_pub = nh_global.advertise<geometry_msgs::PoseArray>("/swarm/affine_basis", 10); 
    ros::Publisher raw_pos_pub = nh_global.advertise<mavros_msgs::PositionTarget>(uav_ns + "/mavros/setpoint_raw/local", 10); 
    sys_cmd_pub = nh_global.advertise<std_msgs::String>("/gcs/system_cmd", 10); 
    
    ros::Subscriber cmd_sub = nh_global.subscribe("/gcs/system_cmd", 10, cmdCb); 
    ros::Subscriber multi_wp_sub = nh_global.subscribe("/gcs/multi_waypoints", 10, multiWpCb); 
    ros::Subscriber form_sub = nh_global.subscribe("/gcs/formation_cmd", 10, formCb); 
    ros::Subscriber affine_sub = nh_global.subscribe("/gcs/affine_cmd", 10, affineCmdCb); 
    ros::Subscriber state_sub = nh_global.subscribe(uav_ns + "/mavros/state", 10, stateCb); 
    
    // [专属频道订阅] 只听地面站定向发给自己的航路
    std::string route_topic = uav_ns + "/route_path";
    ros::Subscriber route_sub = nh_global.subscribe(route_topic, 10, routePathCb); 
    
    // 动态扩容至 9 路，全面订阅全部机群位姿
    ros::Subscriber pose_subs[9]; 
    for (int i = 0; i < 9; i++) {
        pose_subs[i] = nh_global.subscribe<geometry_msgs::PoseStamped>(
            "/plane_" + std::to_string(i) + "/mavros/local_position/pose", 
            10, boost::bind(&poseCb, _1, i)
        );
    }

    ros::ServiceClient arming_client = nh_global.serviceClient<mavros_msgs::CommandBool>(uav_ns + "/mavros/cmd/arming"); 
    ros::ServiceClient set_mode_client = nh_global.serviceClient<mavros_msgs::SetMode>(uav_ns + "/mavros/set_mode"); 
    ros::ServiceClient vtol_client = nh_global.serviceClient<mavros_msgs::CommandVtolTransition>(uav_ns + "/mavros/cmd/vtol_transition"); 
    ros::ServiceClient param_client = nh_global.serviceClient<mavros_msgs::ParamSet>(uav_ns + "/mavros/param/set"); 

    ros::Rate rate(20.0); 
    
    // 6号机出生点虚拟对齐，防止起飞偏航
    geometry_msgs::PoseStamped v_center; 
    v_center.pose.position.x = (global_id == 6) ? -45.0 : 0.0; 
    v_center.pose.position.y = 0.0; 
    v_center.pose.position.z = 50.0; 
    v_center.pose.orientation.w = 1.0; 

    bool is_ready = false, params_configured = false, is_vtol_fw = false, offboard_logged = false; 
    double t = 0.0, current_yaw = 0.0, current_speed = 0.0, filtered_stress = 0.0; 
    double current_bx[3] = {0.0, -15.0, -15.0}, current_by[3] = {0.0, 15.0, -15.0};
    
    // 针对 6 号领机的相对初始站位
    if (global_id == 6) { current_bx[1] = -60.0; current_by[1] = 15.0; current_bx[2] = -60.0; current_by[2] = -15.0; }

    double last_lx = v_center.pose.position.x, last_ly = 0.0, last_lz = 50.0;
    double filtered_vx = 0.0, filtered_vy = 0.0, filtered_vz = 0.0; 

    ros::Time last_srv_time = ros::Time::now(), last_loop_time = ros::Time::now(), connected_time = ros::Time::now(); 

    ROS_INFO("UAV %d Tactical Brain Online.", global_id); 

    while(ros::ok()) { 
        ros::Time current_time = ros::Time::now(); 
        double real_dt = std::min(std::max((current_time - last_loop_time).toSec(), 0.001), 0.1);
        last_loop_time = current_time; 

        if (!is_ready && current_state.connected && current_state.mode != "UNKNOWN") {
            is_ready = true; connected_time = ros::Time::now();
        }

        // ================= 参数配置与 CPU 防卡顿死缠烂打机制 =================
        if (is_ready && !params_configured && (ros::Time::now() - connected_time).toSec() > 3.0) {
            bool success = setPX4Param(param_client, "MIS_TAKEOFF_ALT", 50.0); 
            setPX4Param(param_client, "MPC_TKO_SPEED", 5.0); 
            setPX4Param(param_client, "MPC_Z_VEL_MAX_UP", 8.0); 
            setPX4Param(param_client, "MPC_XY_VEL_MAX", 20.0); 
            setPX4Param(param_client, "CBRK_AIRSPD_CHK", 162128); 
            setPX4Param(param_client, "COM_ARM_ARSP_EN", 0); 
            
            if (success) {
                params_configured = true; 
                ROS_INFO("UAV %d: PX4 Parameters Configured Securely.", global_id);
            } else {
                connected_time = ros::Time::now() - ros::Duration(1.0); 
            }
        }

        if (sys_cmd == "TAKEOFF" && is_taking_off && leader_actual_pose.pose.position.z > 45.0) {
            is_taking_off = false; 
            traj_cmd = (route_queue.empty()) ? "TRAJ_HOVER" : "TRAJ_WAYPOINT";
            sys_cmd = "FLYING"; 
            std_msgs::String b_msg; b_msg.data = "FLYING"; sys_cmd_pub.publish(b_msg); 
        }

        // ================= 阵型防撕裂应力计算 (仅0号主群) =================
        if (global_id == 0) {
            double raw_stress_error = 0.0; 
            for (int i = 0; i < 6; ++i) { 
                double sum_x = 0.0, sum_y = 0.0; 
                for (int j = 0; j < 6; ++j) { 
                    double sx = 0.0, sy = 0.0; get_spawn_pos(j, sx, sy); 
                    sum_x += Omega[formation_type][i][j] * (uav_poses[j].pose.position.x + sx);
                    sum_y += Omega[formation_type][i][j] * (uav_poses[j].pose.position.y + sy);
                }
                raw_stress_error += sqrt(sum_x * sum_x + sum_y * sum_y);
            }
            filtered_stress = 0.95 * filtered_stress + 0.05 * raw_stress_error;
        } else {
            filtered_stress = 0.0; 
        }

        double target_speed = 0.0, cruise_speed = 5.5, min_flight_speed = 3.0; 
        if ((sys_cmd == "FLYING" || sys_cmd == "TAKEOFF") && traj_cmd != "TRAJ_HOVER") {
            target_speed = is_reorganizing ? min_flight_speed : (cruise_speed - filtered_stress * 0.15); 
            if (target_speed < min_flight_speed) target_speed = min_flight_speed; 
            if (target_speed > cruise_speed) target_speed = cruise_speed;
        }

        double accel_limit = 2.0; 
        if (current_speed < target_speed) current_speed = std::min(current_speed + accel_limit * real_dt, target_speed);
        else if (current_speed > target_speed) current_speed = std::max(current_speed - accel_limit * real_dt, target_speed);
        if (is_reorganizing) { reorg_timer += real_dt; if (reorg_timer > 30.0) is_reorganizing = false; }

        // ================= 基底重构解算 =================
        double target_bx[3] = {0.0}, target_by[3] = {0.0}; 
        if (use_custom_basis && global_id == 0) {
            double w_bx1 = custom_wp_x1 - custom_wp_x0, w_by1 = custom_wp_y1 - custom_wp_y0;
            double w_bx2 = custom_wp_x2 - custom_wp_x0, w_by2 = custom_wp_y2 - custom_wp_y0;
            target_bx[1] = w_bx1 * cos(-current_yaw) - w_by1 * sin(-current_yaw);
            target_by[1] = w_bx1 * sin(-current_yaw) + w_by1 * cos(-current_yaw);
            target_bx[2] = w_bx2 * cos(-current_yaw) - w_by2 * sin(-current_yaw);
            target_by[2] = w_bx2 * sin(-current_yaw) + w_by2 * cos(-current_yaw);
        } else {
            double offset_uav = (global_id == 6) ? -45.0 : 0.0;
            switch(formation_type) {
                case 0: target_bx[1] = -15.0 + offset_uav; target_by[1] = 15.0; target_bx[2] = -15.0 + offset_uav; target_by[2] = -15.0; break;
                case 1: target_bx[1] = 0.0 + offset_uav; target_by[1] = 20.0; target_bx[2] = 0.0 + offset_uav; target_by[2] = -20.0; break;
                default: target_bx[1] = -15.0 + offset_uav; target_by[1] = 15.0; target_bx[2] = -15.0 + offset_uav; target_by[2] = -15.0; break;
            }
        }
        for (int i = 0; i < 3; ++i) { 
            target_bx[i] = target_bx[i] * global_scale_x + global_offset_x; 
            target_by[i] = target_by[i] * global_scale_y + global_offset_y; 
        }

        // ================= VTOL 智能切换 =================
        int desired_vtol_state = is_vtol_fw ? 4 : 3; 
        bool force_mc = (traj_cmd == "TRAJ_HOVER"); 
        if (traj_cmd == "TRAJ_WAYPOINT") { 
            if (sqrt(pow(target_wp.x - v_center.pose.position.x, 2) + pow(target_wp.y - v_center.pose.position.y, 2)) < 100.0) force_mc = true; 
        }
        if (sys_cmd == "TAKEOFF" || sys_cmd == "LAND") desired_vtol_state = 3; 
        else if (sys_cmd == "FLYING") desired_vtol_state = (force_mc) ? 3 : ((current_speed > 12.0) ? 4 : 3);

        if (ros::Time::now() - last_srv_time > ros::Duration(0.5)) {
            bool srv_called = false;
            if (sys_cmd == "TAKEOFF" || sys_cmd == "FLYING" || sys_cmd == "SWITCH_QGC") {
                if (!current_state.armed) { mavros_msgs::CommandBool arm; arm.request.value = true; arming_client.call(arm); srv_called = true; } 
                else if (current_state.mode != "OFFBOARD") { mavros_msgs::SetMode mode; mode.request.custom_mode = "OFFBOARD"; set_mode_client.call(mode); srv_called = true; } 
                else if (sys_cmd == "FLYING" && !offboard_logged) { offboard_logged = true; }
            } else if (sys_cmd == "LAND" && current_state.mode != "AUTO.LAND" && !is_vtol_fw) {
                mavros_msgs::SetMode mode; mode.request.custom_mode = "AUTO.LAND"; set_mode_client.call(mode); srv_called = true;
            }
            if (!srv_called && ((desired_vtol_state == 4 && !is_vtol_fw) || (desired_vtol_state == 3 && is_vtol_fw))) {
                mavros_msgs::CommandVtolTransition vtol; vtol.request.state = desired_vtol_state;
                if (vtol_client.call(vtol)) is_vtol_fw = (desired_vtol_state == 4); srv_called = true;
            }
            if (srv_called) last_srv_time = ros::Time::now(); 
        }

        // ================= 高级轨迹与弹仓执行引擎 =================
        if (sys_cmd == "FLYING" || sys_cmd == "TAKEOFF") {
            if (sys_cmd == "FLYING") t += real_dt; 
            double move_vx = 0.0, move_vy = 0.0; 
            
            if (traj_cmd == "TRAJ_CIRCLE") { 
                double target_omega = 0.08; traj_timer += real_dt; 
                if (traj_timer >= (2.0 * M_PI / 0.08)) { traj_cmd = "TRAJ_STRAIGHT"; traj_timer = 0.0; } 
                current_yaw += target_omega * real_dt; 
                move_vx = current_speed * cos(current_yaw); move_vy = current_speed * sin(current_yaw); 
                
            } else if (traj_cmd == "TRAJ_EIGHT") { // 8字绕飞
                double target_omega = 0.1 * sin(0.04 * t); traj_timer += real_dt; 
                if (traj_timer >= (2.0 * M_PI / 0.04)) { traj_cmd = "TRAJ_STRAIGHT"; traj_timer = 0.0; } 
                current_yaw += target_omega * real_dt;
                move_vx = current_speed * cos(current_yaw); move_vy = current_speed * sin(current_yaw);
                
            } else if (traj_cmd == "TRAJ_STRAIGHT") { 
                move_vx = current_speed * cos(current_yaw); move_vy = current_speed * sin(current_yaw);
                
            } else if (traj_cmd == "TRAJ_LISSAJOUS") { // 李萨如曲线
                traj_timer += real_dt; double a_freq = 0.04, b_freq = 0.08; 
                double vx = 1.0 * a_freq * cos(a_freq * traj_timer); double vy = 1.0 * b_freq * cos(b_freq * traj_timer);
                double target_yaw = atan2(vy, vx), yaw_err = target_yaw - current_yaw; 
                while (yaw_err > M_PI) yaw_err -= 2.0 * M_PI; while (yaw_err < -M_PI) yaw_err += 2.0 * M_PI; 
                current_yaw += 2.0 * yaw_err * real_dt; 
                move_vx = current_speed * cos(current_yaw); move_vy = current_speed * sin(current_yaw);
                if (traj_timer >= (2.0 * M_PI / a_freq)) { traj_cmd = "TRAJ_STRAIGHT"; traj_timer = 0.0; } 
                
            } else if (traj_cmd == "TRAJ_WAYPOINT") { // 核心航点弹仓追踪
                double dx = target_wp.x - v_center.pose.position.x;
                double dy = target_wp.y - v_center.pose.position.y;
                double dz = target_wp.z - v_center.pose.position.z;
                
                double dist_xy = sqrt(dx * dx + dy * dy); 
                double dist_xyz = sqrt(dx * dx + dy * dy + dz * dz); 
                
                if (dist_xyz > 2.0) { 
                    if (dist_xy > 0.5) { 
                        double target_yaw = atan2(dy, dx), yaw_err = target_yaw - current_yaw; 
                        while (yaw_err > M_PI) yaw_err -= 2.0 * M_PI; while (yaw_err < -M_PI) yaw_err += 2.0 * M_PI; 
                        current_yaw += 1.0 * yaw_err * real_dt; 
                        move_vx = current_speed * cos(target_yaw); move_vy = current_speed * sin(target_yaw);
                    }
                    if (fabs(dz) > 0.5) { 
                        v_center.pose.position.z += ((dz < 0.0) ? -1.0 : 1.0) * std::min(2.0, fabs(dz)) * real_dt; 
                    }
                } else { 
                    // 弹仓出队机制
                    if (route_queue.size() > 1) {
                        route_queue.erase(route_queue.begin()); 
                        target_wp = route_queue.front();        
                        ROS_INFO("UAV %d: Reached Waypoint. Proceeding to next! (Remaining: %lu)", global_id, route_queue.size());
                    } else {
                        route_queue.clear();
                        traj_cmd = "TRAJ_HOVER"; 
                        ROS_INFO("UAV %d: Tactical Route execution complete! Hovering in formation.", global_id); 
                    }
                }
                
            } else if (traj_cmd == "TRAJ_HOVER") { 
                move_vx = 0.0; move_vy = 0.0; 
                if (use_user_yaw) { // 悬停偏航控制
                    double yaw_err = user_target_yaw - current_yaw; 
                    while (yaw_err > M_PI) yaw_err -= 2.0 * M_PI; while (yaw_err < -M_PI) yaw_err += 2.0 * M_PI; 
                    current_yaw += 1.5 * yaw_err * real_dt; 
                }
            }
            
            v_center.pose.position.x += move_vx * real_dt; 
            v_center.pose.position.y += move_vy * real_dt; 
            v_center.pose.orientation.w = cos(current_yaw * 0.5); 
            v_center.pose.orientation.z = sin(current_yaw * 0.5);
        }

        // ================= 基底发布 =================
        geometry_msgs::PoseArray basis_msg; basis_msg.header.stamp = ros::Time::now(); 
        basis_msg.header.frame_id = (is_reorganizing ? "RESHAPE" : "STABLE") + std::string(is_vtol_fw ? "_FW" : "_MC"); 
        for (int i = 0; i < 3; i++) { 
            current_bx[i] += 1.5 * real_dt * (target_bx[i] - current_bx[i]); current_by[i] += 1.5 * real_dt * (target_by[i] - current_by[i]);
            double rotated_bx = current_bx[i] * cos(current_yaw) - current_by[i] * sin(current_yaw);
            double rotated_by = current_bx[i] * sin(current_yaw) + current_by[i] * cos(current_yaw);
            geometry_msgs::Pose p; p.position.x = v_center.pose.position.x + rotated_bx; p.position.y = v_center.pose.position.y + rotated_by; p.position.z = v_center.pose.position.z; p.orientation = v_center.pose.orientation; 
            basis_msg.poses.push_back(p); 
        }
        virtual_center_pub.publish(v_center); 
        
        // 只有 0 号主群发布全局应力基底；6号独立群不需要发送，避免干扰僚机
        if (global_id == 0) affine_basis_pub.publish(basis_msg); 
        
        // ================= 底层指令发布 =================
        if (sys_cmd != "SWITCH_QGC" && sys_cmd != "LAND") { 
            mavros_msgs::PositionTarget pt; pt.header.stamp = ros::Time::now(); pt.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED; pt.type_mask = 2496; 
            pt.position = basis_msg.poses[0].position; 
            filtered_vx = 0.8 * filtered_vx + 0.2 * ((pt.position.x - last_lx) / real_dt); 
            filtered_vy = 0.8 * filtered_vy + 0.2 * ((pt.position.y - last_ly) / real_dt); 
            filtered_vz = 0.8 * filtered_vz + 0.2 * ((pt.position.z - last_lz) / real_dt);
            pt.velocity.x = filtered_vx; pt.velocity.y = filtered_vy; pt.velocity.z = filtered_vz; 
            last_lx = pt.position.x; last_ly = pt.position.y; last_lz = pt.position.z; pt.yaw = current_yaw; 

            double err_x = pt.position.x - leader_actual_pose.pose.position.x; double err_y = pt.position.y - leader_actual_pose.pose.position.y; double err_z = pt.position.z - leader_actual_pose.pose.position.z;
            double comp_x = 0.1 * err_x; double comp_y = 0.1 * err_y; double comp_z = 0.1 * err_z;
            double comp_mag = sqrt(comp_x*comp_x + comp_y*comp_y + comp_z*comp_z);
            if (comp_mag > 1.5) { comp_x = (comp_x/comp_mag)*1.5; comp_y = (comp_y/comp_mag)*1.5; comp_z = (comp_z/comp_mag)*1.5; }
            pt.velocity.x += comp_x; pt.velocity.y += comp_y; pt.velocity.z += comp_z;
            raw_pos_pub.publish(pt); 
        }
        ros::spinOnce(); rate.sleep(); 
    }
    return 0; 
}