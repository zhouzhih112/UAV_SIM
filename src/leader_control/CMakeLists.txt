cmake_minimum_required(VERSION 3.0.2)
project(leader_control)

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

add_executable(leader_node src/leader_node.cpp)
target_link_libraries(leader_node
  ${catkin_LIBRARIES}
)



# =======================================================
# [新增] 通用集群智能体大脑编译规则
# =======================================================
add_executable(swarm_agent_node src/swarm_agent_node.cpp)
target_link_libraries(swarm_agent_node ${catkin_LIBRARIES})
add_dependencies(swarm_agent_node ${catkin_EXPORTED_TARGETS} ${gtest_LIBRARIES})