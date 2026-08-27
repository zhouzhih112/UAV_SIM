cmake_minimum_required(VERSION 3.0.2)
# 这里必须是包名
project(follower_control) 

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  roscpp
  std_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

# 开启 C++14 支持 (Noetic 必备)
add_compile_options(-std=c++14)

# 这里才是节点名
add_executable(follower_node src/follower_node.cpp) 
target_link_libraries(follower_node
  ${catkin_LIBRARIES}
)