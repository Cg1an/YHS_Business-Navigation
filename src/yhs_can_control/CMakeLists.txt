cmake_minimum_required(VERSION 2.8.3)
project(yhs_can_control)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  message_generation
  yhs_msgs
  tf
  tf2
)

generate_messages(
   DEPENDENCIES
   std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}_node
  CATKIN_DEPENDS roscpp rospy std_msgs message_runtime 
)


link_directories(
  include
  include/yhs_can_control
  ${catkin_INCLUDE_DIRS} yhs_can_control
)

include_directories(
  include
  include/yhs_can_control
  ${catkin_INCLUDE_DIRS} yhs_can_control
)

add_executable(${PROJECT_NAME}_node 
  src/common/can_control.cc
  src/common/ultrasonic_monitor.cc
  src/chassis/fw_can_control.cc
  src/chassis/fr_can_control.cc
  src/chassis/dt_can_control.cc
  src/chassis/mk_can_control.cc
  src/main.cc
)

add_dependencies(${PROJECT_NAME}_node 
  ${${PROJECT_NAME}_EXPORTED_TARGETS} 
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(${PROJECT_NAME}_node
   ${catkin_LIBRARIES}
)
