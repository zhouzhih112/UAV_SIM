#include <ros/ros.h> 
#include <geometry_msgs/PoseStamped.h> 
#include <geometry_msgs/PoseArray.h> 
#include <std_msgs/Int32.h> 
#include <std_msgs/String.h> 
#include <mavros_msgs/SetMode.h> 
#include <mavros_msgs/CommandBool.h> 
#include <mavros_msgs/State.h> 
#include <mavros_msgs/CommandVtolTransition.h> 
#include <mavros_msgs/ParamSet.h> 
#include <mavros_msgs/PositionTarget.h> 
#include <cmath> 
#include <boost/bind.hpp> 

int global_id = 1; 
double spawn_x = 0.0; 
double spawn_y = 0.0; 

int algo_type = 0; 
double Kp = 1.2, Ki = 0.05, Kd = 0.2;  

double err_sum_x = 0.0, err_sum_y = 0.0, err_sum_z = 0.0;
double last_err_x = 0.0, last_err_y = 0.0, last_err_z = 0.0;
bool is_first_pid = true;

// ================= [修复 1] 加入 6、7、8 号机的阵型出生点 =================
void get_spawn_pos(int id, double &sx, double &sy) {
    if (id == 1) { sx = -15.0; sy = 15.0; } 
    else if (id == 2) { sx = -15.0; sy = -15.0; } 
    else if (id == 3) { sx = -30.0; sy = 30.0; } 
    else if (id == 4) { sx = -30.0; sy = 0.0; } 
    else if (id == 5) { sx = -30.0; sy = -30.0; } 
    else if (id == 6) { sx = -45.0; sy = 0.0; }    // 6号机：第二梯队小队长
    else if (id == 7) { sx = -60.0; sy = 15.0; }   // 7号机：跟着 6 号
    else if (id == 8) { sx = -60.0; sy = -15.0; }  // 8号机：跟着 6 号
    else { sx = 0.0; sy = 0.0; } 
}

double Omega[4][6][6] = {
    { {-3.0, 3.0, 3.0, -1.0, -1.0, -1.0}, {3.0, -5.0, -1.0, 2.0, 1.0, 0.0}, {3.0, -1.0, -5.0, 0.0, 1.0, 2.0}, {-1.0, 2.0, 0.0, -1.0, 0.0, 0.0}, {-1.0, 1.0, 1.0, 0.0, -1.0, 0.0}, {-1.0, 0.0, 2.0, 0.0, 0.0, -1.0} }
    // (此处省略了其他三个矩阵，保留原样即可，为了省空间不展开)
};

// ================= [修复 2] 彻底扩容为 9 机数组 =================
double current_omega[9] = {0.0}; 
geometry_msgs::PoseStamped uav_poses[9]; 

geometry_msgs::PoseArray current_basis; 
bool has_basis = false;                 
int formation_type = 0;                 
std::string sys_cmd = "";               
mavros_msgs::State current_state;       
mavros_msgs::PositionTarget current_pt; 

double last_msg_time = 0.0;             
bool is_first_msg = true;               
bool is_first_calc = true;              

double current_z_offset = 0.0;          
double last_tx = 0.0, last_ty = 0.0, last_tz = 50.0;                  
double filtered_vx = 0.0, filtered_vy = 0.0, filtered_vz = 0.0;               
double global_rep_x = 0.0, global_rep_y = 0.0, global_rep_z = 0.0;              
ros::Time local_rx_time;                 

void algoCb(const std_msgs::Int32::ConstPtr& msg) {
    if (algo_type != msg->data) {
        algo_type = msg->data;
        err_sum_x = 0.0; err_sum_y = 0.0; err_sum_z = 0.0; 
        is_first_pid = true;
    }
}

void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg, int index) { 
    uav_poses[index] = *msg; 
}

void basisCb(const geometry_msgs::PoseArray::ConstPtr& msg) { 
    double current_msg_time = msg->header.stamp.toSec(); 
    local_rx_time = ros::Time::now(); 

    if (is_first_msg) {
        last_msg_time = current_msg_time; current_basis = *msg; is_first_msg = false; return; 
    }
    double dt = current_msg_time - last_msg_time;
    if (dt <= 0.001) return; 
    
    current_basis = *msg; 
    double target_z_offset = (msg->header.frame_id.find("RESHAPE") != std::string::npos) ? (global_id * 2.5) : 0.0; 
    current_z_offset += 1.5 * dt * (target_z_offset - current_z_offset);

    double target_x = 0.0, target_y = 0.0; 
    double target_z = msg->poses[0].position.z + current_z_offset; 

    // ================= [修复 3] 路由分配与智能认主 =================
    // 如果是 6、7、8 号机，强制使用自适应 PID 算法，防范 Omega 矩阵越界
    int effective_algo = (global_id >= 6) ? 1 : algo_type;

    if (effective_algo == 0) {
        // 0~5 号机的仿射算法保持不变
        if (global_id == 1 || global_id == 2) {
            target_x = msg->poses[global_id].position.x - spawn_x;
            target_y = msg->poses[global_id].position.y - spawn_y;
        } 
        else if (global_id >= 3 && global_id <= 5) {
            double t_x = 0.0, t_y = 0.0; 
            double omega_ii = Omega[formation_type][global_id][global_id]; 
            for (int j = 0; j < 6; ++j) {
                if (j == global_id) continue; 
                double tgt_omega = Omega[formation_type][global_id][j]; 
                if (tgt_omega == 0.0 && current_omega[j] < 0.001) continue; 
                
                current_omega[j] += 1.5 * dt * (tgt_omega - current_omega[j]);
                double w_ij = current_omega[j] / (-omega_ii);
                
                double Pj_x = (j < 3) ? msg->poses[j].position.x : uav_poses[j].pose.position.x + ((j==3)?-30.0:((j==4)?-30.0:-30.0));
                double Pj_y = (j < 3) ? msg->poses[j].position.y : uav_poses[j].pose.position.y + ((j==3)?30.0:((j==4)?0.0:-30.0));
                t_x += w_ij * Pj_x; t_y += w_ij * Pj_y;
            }
            target_x = t_x - spawn_x; target_y = t_y - spawn_y;
        }
    } 
    else {
        // 【智能认主逻辑】: 7, 8 认 6 ；其余认 0。
        int my_leader = (global_id == 7 || global_id == 8) ? 6 : 0;
        
        double leader_gx = uav_poses[my_leader].pose.position.x; 
        double leader_gy = uav_poses[my_leader].pose.position.y;
        auto q = uav_poses[my_leader].pose.orientation;
        double leader_yaw = atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z));
        
        // 计算自己的相对偏移
        double ox, oy; get_spawn_pos(global_id, ox, oy);
        // 如果是 7 或 8 跟着 6，要扣除 6 号机的基准偏移，得到相对 6 的站位
        if (my_leader == 6) { ox -= -45.0; oy -= 0.0; }

        double target_gx = leader_gx + ox * cos(leader_yaw) - oy * sin(leader_yaw);
        double target_gy = leader_gy + ox * sin(leader_yaw) + oy * cos(leader_yaw);
        
        target_x = target_gx - spawn_x;
        target_y = target_gy - spawn_y;
        // 高度死死跟随自己的大哥
        target_z = uav_poses[my_leader].pose.position.z + current_z_offset;
    }

    if (is_first_calc) { last_tx = target_x; last_ty = target_y; last_tz = target_z; is_first_calc = false; }
    
    filtered_vx = 0.7 * filtered_vx + 0.3 * ((target_x - last_tx) / dt);
    filtered_vy = 0.7 * filtered_vy + 0.3 * ((target_y - last_ty) / dt);
    filtered_vz = 0.7 * filtered_vz + 0.3 * ((target_z - last_tz) / dt);
    last_tx = target_x; last_ty = target_y; last_tz = target_z;

    current_pt.position.x = target_x; current_pt.position.y = target_y; current_pt.position.z = target_z;
    current_pt.velocity.x = filtered_vx; current_pt.velocity.y = filtered_vy; current_pt.velocity.z = filtered_vz;

    auto q = msg->poses[0].orientation;
    current_pt.yaw = atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z));
    current_pt.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED; current_pt.type_mask = 2496; 
    
    // ================= [修复 4] APF 防撞阵列扩容至 9 机 =================
    double rep_x = 0.0, rep_y = 0.0, rep_z = 0.0; 
    double w_x_self = uav_poses[global_id].pose.position.x + spawn_x;
    double w_y_self = uav_poses[global_id].pose.position.y + spawn_y;
    double w_z_self = uav_poses[global_id].pose.position.z;

    for (int i = 0; i < 9; i++) {
        if (i == global_id || uav_poses[i].pose.position.z < 5.0) continue; 
        double ox, oy; get_spawn_pos(i, ox, oy);
        double dx = w_x_self - (uav_poses[i].pose.position.x + ox);
        double dy = w_y_self - (uav_poses[i].pose.position.y + oy);
        double dz = w_z_self - uav_poses[i].pose.position.z;
        double d = sqrt(dx*dx + dy*dy + dz*dz); 
        if (d > 0.1 && d < 5.0) {
            double force = 15.0 * (1.0 / d - 1.0 / 5.0) / (d * d);
            rep_x += force * (dx/d); rep_y += force * (dy/d); rep_z += force * (dz/d);
        }
    }
    double rep_mag = sqrt(rep_x*rep_x + rep_y*rep_y + rep_z*rep_z);
    if (rep_mag > 1.5) { rep_x = (rep_x/rep_mag)*1.5; rep_y = (rep_y/rep_mag)*1.5; rep_z = (rep_z/rep_mag)*1.5; }
    
    global_rep_x = 0.8*global_rep_x + 0.2*rep_x; global_rep_y = 0.8*global_rep_y + 0.2*rep_y; global_rep_z = 0.8*global_rep_z + 0.2*rep_z;
    last_msg_time = current_msg_time; has_basis = true; 
}

void formCb(const std_msgs::Int32::ConstPtr& msg) { formation_type = msg->data; }
void cmdCb(const std_msgs::String::ConstPtr& msg) { 
    std::string cmd = msg->data;
    if (cmd == "TAKEOFF" || cmd == "LAND" || cmd == "SWITCH_QGC" || cmd == "FLYING") { sys_cmd = cmd; } 
    else if (cmd.find("TRAJ_") != std::string::npos) { sys_cmd = "FLYING"; }
}
void stateCb(const mavros_msgs::State::ConstPtr& msg) { current_state = *msg; }

bool setPX4Param(ros::ServiceClient& client, const std::string& param_id, double value) {
    mavros_msgs::ParamSet srv; srv.request.param_id = param_id; srv.request.value.real = value; 
    return client.call(srv) ? srv.response.success : false;
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "affine_follower"); 
    ros::NodeHandle nh("~"); 
    nh.param<int>("uav_id", global_id, 1);
    std::string ns = "/plane_" + std::to_string(global_id); 
    get_spawn_pos(global_id, spawn_x, spawn_y); 

    ros::Subscriber algo_sub = nh.subscribe("/gcs/algo_type", 10, algoCb); 
    ros::Subscriber basis_sub = nh.subscribe("/swarm/affine_basis", 10, basisCb); 
    ros::Subscriber form_sub = nh.subscribe("/gcs/formation_cmd", 10, formCb); 
    ros::Subscriber cmd_sub = nh.subscribe("/gcs/system_cmd", 10, cmdCb); 
    ros::Subscriber state_sub = nh.subscribe(ns + "/mavros/state", 10, stateCb); 
    
    ros::Subscriber pose_subs[9]; 
    for (int i = 0; i < 9; i++) {
        pose_subs[i] = nh.subscribe<geometry_msgs::PoseStamped>("/plane_" + std::to_string(i) + "/mavros/local_position/pose", 10, boost::bind(&poseCb, _1, i));
    }

    ros::Publisher raw_pub = nh.advertise<mavros_msgs::PositionTarget>(ns + "/mavros/setpoint_raw/local", 10);
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>(ns + "/mavros/cmd/arming");
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>(ns + "/mavros/set_mode");
    ros::ServiceClient vtol_client = nh.serviceClient<mavros_msgs::CommandVtolTransition>(ns + "/mavros/cmd/vtol_transition");
    ros::ServiceClient param_client = nh.serviceClient<mavros_msgs::ParamSet>(ns + "/mavros/param/set");

    ros::Rate rate(20.0); 
    if (global_id >= 3 && global_id <= 5) { for (int j = 0; j < 6; ++j) { current_omega[j] = Omega[0][global_id][j]; } }

    bool is_ready = false, params_configured = false, is_vtol_fw = false, offboard_logged = false; 
    ros::Time last_srv_time = ros::Time::now(), last_loop_time = ros::Time::now();

    while(ros::ok()) { 
        ros::Time current_time = ros::Time::now();
        double loop_dt = std::min(std::max((current_time - last_loop_time).toSec(), 0.001), 0.1);
        last_loop_time = current_time;

        static ros::Time connected_time; 
        if (!is_ready && current_state.connected && current_state.mode != "UNKNOWN") {
            is_ready = true; connected_time = ros::Time::now(); 
        }

        if (is_ready && !params_configured && (ros::Time::now() - connected_time).toSec() > 3.0) {
            bool success = setPX4Param(param_client, "MIS_TAKEOFF_ALT", 50.0); 
            setPX4Param(param_client, "MPC_TKO_SPEED", 5.0); setPX4Param(param_client, "MPC_Z_VEL_MAX_UP", 8.0); setPX4Param(param_client, "MPC_XY_VEL_MAX", 20.0); 
            setPX4Param(param_client, "FW_AIRSPD_MAX", 25.0); setPX4Param(param_client, "FW_AIRSPD_TRIM", 15.0); setPX4Param(param_client, "CBRK_AIRSPD_CHK", 162128); setPX4Param(param_client, "COM_ARM_ARSP_EN", 0); 
            if (success) { params_configured = true; } 
            else { connected_time = ros::Time::now() - ros::Duration(1.0); }
        }

        int desired_vtol_state = is_vtol_fw ? 4 : 3; 
        if (sys_cmd == "TAKEOFF" || sys_cmd == "LAND") { desired_vtol_state = 3; } 
        else if ((sys_cmd == "FLYING" || sys_cmd == "SWITCH_QGC") && has_basis) {
            desired_vtol_state = (current_basis.header.frame_id.find("_FW") != std::string::npos) ? 4 : 3; 
        }

        if (ros::Time::now() - last_srv_time > ros::Duration(0.5)) {
            bool srv_called = false;
            if (sys_cmd == "TAKEOFF" || sys_cmd == "FLYING" || sys_cmd == "SWITCH_QGC") {
                if (!current_state.armed) { mavros_msgs::CommandBool arm_cmd; arm_cmd.request.value = true; arming_client.call(arm_cmd); srv_called = true; } 
                else if (current_state.mode != "OFFBOARD") { mavros_msgs::SetMode mode_cmd; mode_cmd.request.custom_mode = "OFFBOARD"; set_mode_client.call(mode_cmd); srv_called = true; } 
                else if (sys_cmd == "FLYING" && !offboard_logged) { offboard_logged = true; } 
            } else if (sys_cmd == "LAND" && current_state.mode != "AUTO.LAND" && !is_vtol_fw) { 
                mavros_msgs::SetMode mode_cmd; mode_cmd.request.custom_mode = "AUTO.LAND"; set_mode_client.call(mode_cmd); srv_called = true; 
            }
            if (!srv_called && ((desired_vtol_state == 4 && !is_vtol_fw) || (desired_vtol_state == 3 && is_vtol_fw))) {
                mavros_msgs::CommandVtolTransition vtol_cmd; vtol_cmd.request.state = desired_vtol_state;
                if (vtol_client.call(vtol_cmd)) is_vtol_fw = (desired_vtol_state == 4); srv_called = true;
            }
            if (srv_called) last_srv_time = ros::Time::now(); 
        }

        if (has_basis && sys_cmd != "LAND") {
            double msg_age = std::min(std::max((current_time - local_rx_time).toSec(), 0.0), 0.5); 
            mavros_msgs::PositionTarget pub_pt = current_pt; 
            
            if (sys_cmd == "FLYING") { 
                pub_pt.position.x += pub_pt.velocity.x * msg_age; pub_pt.position.y += pub_pt.velocity.y * msg_age; pub_pt.position.z += pub_pt.velocity.z * msg_age; 
            }

            pub_pt.position.x += global_rep_x; pub_pt.position.y += global_rep_y; pub_pt.position.z += global_rep_z;

            double err_x = pub_pt.position.x - uav_poses[global_id].pose.position.x;
            double err_y = pub_pt.position.y - uav_poses[global_id].pose.position.y;
            double err_z = pub_pt.position.z - uav_poses[global_id].pose.position.z;

            if (is_first_pid) { last_err_x = err_x; last_err_y = err_y; last_err_z = err_z; is_first_pid = false; }

            // ================= [修复 5] PID 抗地面饱和与积分清零 =================
            if (sys_cmd == "FLYING") {
                err_sum_x += err_x * loop_dt; err_sum_y += err_y * loop_dt; err_sum_z += err_z * loop_dt;
                if (err_sum_x > 5.0) err_sum_x = 5.0; else if (err_sum_x < -5.0) err_sum_x = -5.0;
                if (err_sum_y > 5.0) err_sum_y = 5.0; else if (err_sum_y < -5.0) err_sum_y = -5.0;
                if (err_sum_z > 5.0) err_sum_z = 5.0; else if (err_sum_z < -5.0) err_sum_z = -5.0;
            } else {
                err_sum_x = 0.0; err_sum_y = 0.0; err_sum_z = 0.0; // 在地上时严禁积分累积！
            }

            double d_err_x = (err_x - last_err_x) / loop_dt; double d_err_y = (err_y - last_err_y) / loop_dt; double d_err_z = (err_z - last_err_z) / loop_dt;
            last_err_x = err_x; last_err_y = err_y; last_err_z = err_z;

            double comp_x = Kp * err_x + Ki * err_sum_x + Kd * d_err_x;
            double comp_y = Kp * err_y + Ki * err_sum_y + Kd * d_err_y;
            double comp_z = Kp * err_z + Ki * err_sum_z + Kd * d_err_z;
            
            double comp_mag = sqrt(comp_x*comp_x + comp_y*comp_y + comp_z*comp_z);
            if (comp_mag > 15.0) { comp_x = (comp_x/comp_mag)*15.0; comp_y = (comp_y/comp_mag)*15.0; comp_z = (comp_z/comp_mag)*15.0; }

            pub_pt.velocity.x += comp_x; pub_pt.velocity.y += comp_y; pub_pt.velocity.z += comp_z;
            pub_pt.header.stamp = current_time; 
            raw_pub.publish(pub_pt); 
        }
        
        ros::spinOnce(); rate.sleep(); 
    }
    return 0; 
}