cmake_minimum_required(VERSION 2.8.3)
project(regulated_pure_pursuit_controller)

add_compile_options(-std=c++17)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
        roscpp
        cmake_modules
        base_local_planner
        costmap_2d
        nav_core
        nav_msgs
        pluginlib
        ddynamic_reconfigure
        dynamic_reconfigure
        tf

        mbf_msgs
        mbf_costmap_core
)



link_directories(${catkin_LIBRARY_DIRS})


# dynamic reconfigure
generate_dynamic_reconfigure_options(
    cfg/RegulatedPurePursuitController.cfg
)

catkin_package(
        INCLUDE_DIRS include
        LIBRARIES regulated_pure_pursuit_controller
        CATKIN_DEPENDS
        pluginlib
        roscpp
        base_local_planner
        costmap_2d
        nav_core
        nav_msgs
        pluginlib
        ddynamic_reconfigure
        dynamic_reconfigure
        tf

        mbf_msgs
        mbf_costmap_core
)

include_directories(
        include
        ${catkin_INCLUDE_DIRS}
)


add_library(regulated_pure_pursuit_controller
        src/regulated_pure_pursuit_controller.cpp)


add_dependencies(regulated_pure_pursuit_controller nav_msgs_gencpp)

add_dependencies(regulated_pure_pursuit_controller ${PROJECT_NAME}_gencfg)
add_dependencies(regulated_pure_pursuit_controller ${PROJECT_NAME}_generate_messages_cpp)

target_link_libraries(regulated_pure_pursuit_controller 
                        ${catkin_LIBRARIES})

install(TARGETS regulated_pure_pursuit_controller
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        )

install(FILES regulated_pure_pursuit_controller.xml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
        )

install(DIRECTORY cfg include include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        PATTERN ".svn" EXCLUDE
        )
