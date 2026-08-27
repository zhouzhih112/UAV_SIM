cmake_minimum_required(VERSION 3.0.2)
project(yolov11_ros)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  rospy
  sensor_msgs
  std_msgs
  yolov11_ros_msgs
)

catkin_package(
  CATKIN_DEPENDS cv_bridge rospy sensor_msgs std_msgs yolov11_ros_msgs
)

catkin_install_python(
  PROGRAMS scripts/yolo_v11.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch weights
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
