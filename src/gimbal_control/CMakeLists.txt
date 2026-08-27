cmake_minimum_required(VERSION 3.0.2)
project(gimbal_control)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_compile_options(-std=c++14)

add_executable(gimbal_node src/gimbal_node.cpp)
target_link_libraries(gimbal_node
  ${catkin_LIBRARIES}
)