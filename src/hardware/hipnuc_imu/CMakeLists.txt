cmake_minimum_required(VERSION 3.0.2)
project(hipnuc_imu)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs 
)

include_directories(
  ${catkin_INCLUDE_DIRS} 
)

# --------------- Publisher ---------------
add_executable(publisher 
  src/hipnuc_imu/publisher.cpp
  src/hipnuc_dec/hipnuc_dec.cpp
)
target_link_libraries(publisher 
  ${catkin_LIBRARIES}
) 

# --------------- Listener ---------------
add_executable(listener 
  src/hipnuc_imu/listener.cpp
)
target_link_libraries(listener 
  ${catkin_LIBRARIES}
)

# --------------- Install ---------------
install(TARGETS publisher listener
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
