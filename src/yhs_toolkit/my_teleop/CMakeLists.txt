cmake_minimum_required(VERSION 3.0.2)
project(my_teleop)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES my_teleop
#  CATKIN_DEPENDS geometry_msgs roscpp
#  DEPENDS system_lib
)


include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

add_executable(keyboard_teleop src/keyboard_teleop.cpp)


target_link_libraries(keyboard_teleop ${catkin_LIBRARIES})



