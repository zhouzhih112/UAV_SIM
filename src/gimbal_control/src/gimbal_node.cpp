#include <ros/ros.h>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <sstream>
#include <vector>

std::vector<ros::Publisher> pitch_pubs(6);
std::vector<ros::Publisher> yaw_pubs(6);

void cmdCb(const std_msgs::String::ConstPtr& msg) {
    std::stringstream ss(msg->data);
    int id; double p, y, z;
    ss >> id >> p >> y >> z;
    if(id >= 0 && id < 6) {
        std_msgs::Float64 p_msg, y_msg; 
        p_msg.data = p; y_msg.data = y;
        pitch_pubs[id].publish(p_msg);
        yaw_pubs[id].publish(y_msg);
        ROS_INFO("Gimbal %d Control: P=%.2f, Y=%.2f", id, p, y);
    }
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "gimbal_node");
    ros::NodeHandle nh;

    for(int i=0; i<6; ++i) {
        std::string ns = "/plane_" + std::to_string(i) + "/gimbal";
        pitch_pubs[i] = nh.advertise<std_msgs::Float64>(ns + "/pitch_position_controller/command", 10);
        yaw_pubs[i] = nh.advertise<std_msgs::Float64>(ns + "/yaw_position_controller/command", 10);
    }

    ros::Subscriber sub = nh.subscribe("/gcs/gimbal_cmd", 10, cmdCb);
    ros::spin();
    return 0;
}