cmake_minimum_required(VERSION 3.0.2)
project(aco_swarm_bridge)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mavros_msgs
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS geometry_msgs mavros_msgs nav_msgs roscpp rospy sensor_msgs std_msgs
)

add_compile_options(-std=c++14)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(aco_swarm_agent_node src/aco_swarm_agent_node.cpp)
target_link_libraries(aco_swarm_agent_node ${catkin_LIBRARIES})
add_dependencies(aco_swarm_agent_node ${catkin_EXPORTED_TARGETS})

catkin_install_python(PROGRAMS
  scripts/task_dispatcher_node.py
  scripts/send_task_file.py
  scripts/run_px4_sitl.py
  scripts/aco_swarm_gui.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(PROGRAMS scripts/start_aco_swarm_agent.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS aco_swarm_agent_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config maps matlab
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_task_protocol.py)
endif()
