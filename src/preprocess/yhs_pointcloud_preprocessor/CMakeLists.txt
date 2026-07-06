cmake_minimum_required(VERSION 3.0.2)
project(yhs_pointcloud_preprocessor)

set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS ON CACHE INTERNAL "" FORCE)
set(CMAKE_WARN_DEPRECATED OFF CACHE BOOL "" FORCE)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT MSVC)
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -march=native -mavx2 -mfma")
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  pcl_conversions
  pcl_ros
  roscpp
  sensor_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

find_package(PCL REQUIRED COMPONENTS common)
find_path(TBB_INCLUDE_DIR tbb/parallel_for.h)
find_library(TBB_LIBRARY tbb)

catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs pcl_conversions pcl_ros roscpp sensor_msgs tf2 tf2_geometry_msgs tf2_ros
  DEPENDS PCL
  INCLUDE_DIRS include
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${TBB_INCLUDE_DIR}
)

add_library(yhs_distortion_corrector
  src/distortion_corrector/distortion_corrector.cpp
)

if(TBB_INCLUDE_DIR AND TBB_LIBRARY)
  target_compile_definitions(yhs_distortion_corrector PRIVATE YHS_USE_TBB=1)
endif()

target_link_libraries(yhs_distortion_corrector
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${TBB_LIBRARY}
)

add_library(yhs_polygon_remover
  src/polygon_remover/polygon_remover.cpp
)

target_link_libraries(yhs_polygon_remover
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

add_library(yhs_outlier_remover
  src/outlier_remover/outlier_remover.cpp
)

if(TBB_INCLUDE_DIR AND TBB_LIBRARY)
  target_compile_definitions(yhs_outlier_remover PRIVATE YHS_USE_TBB=1)
endif()

target_link_libraries(yhs_outlier_remover
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${TBB_LIBRARY}
)

add_library(yhs_one_row_cloud_publisher
  src/one_row_cloud_publisher/one_row_cloud_publisher.cpp
)

target_link_libraries(yhs_one_row_cloud_publisher
  ${catkin_LIBRARIES}
)

add_executable(yhs_pointcloud_preprocessor
  src/yhs_pointcloud_preprocessor_node.cpp
)

target_link_libraries(yhs_pointcloud_preprocessor
  yhs_distortion_corrector
  yhs_polygon_remover
  yhs_outlier_remover
  yhs_one_row_cloud_publisher
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${TBB_LIBRARY}
)
