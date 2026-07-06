cmake_minimum_required(VERSION 3.0.2)
project(imu_calib)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++17")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g -fPIC")

find_package(catkin REQUIRED
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
)

find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

catkin_package()

set(ACC_SOURCE_FILES
    ${PROJECT_SOURCE_DIR}/src/acc/allan_acc.cpp
    ${PROJECT_SOURCE_DIR}/src/acc/fitallan_acc.cpp
)
set(GYR_SOURCE_FILES
    ${PROJECT_SOURCE_DIR}/src/gyr/allan_gyr.cpp
    ${PROJECT_SOURCE_DIR}/src/gyr/fitallan_gyr.cpp
)

add_executable(imu_calib
  src/main.cpp
  ${GYR_SOURCE_FILES}
  ${ACC_SOURCE_FILES}
)

target_link_libraries(imu_calib 
  ${catkin_LIBRARIES} 
  ${OpenCV_LIBS} 
  ${CERES_LIBRARIES}
)
