cmake_minimum_required(VERSION 3.10)

find_package(catkin REQUIRED COMPONENTS
  gazebo_msgs
  geometry_msgs
  roscpp
  sensor_msgs
)

add_executable(qgc_map_helper
  src/main.cpp
  src/RosMapBridge.cpp
  src/RosMapBridge.h
  qml/qgc_map_helper.qrc
  ${CMAKE_SOURCE_DIR}/qgcimages.qrc
  ${CMAKE_SOURCE_DIR}/qgcresources.qrc
  ${CMAKE_SOURCE_DIR}/qgroundcontrol.qrc
)

target_include_directories(qgc_map_helper PRIVATE
  src
  ${catkin_INCLUDE_DIRS}
  ${Qt5Location_PRIVATE_INCLUDE_DIRS}
)

target_link_libraries(qgc_map_helper PRIVATE
  qgc
  ${catkin_LIBRARIES}
  Qt5::Core
  Qt5::Location
  Qt5::Network
  Qt5::Positioning
  Qt5::Qml
  Qt5::Quick
)

set_target_properties(qgc_map_helper PROPERTIES
  CXX_STANDARD 14
  CXX_STANDARD_REQUIRED ON
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/build
)
