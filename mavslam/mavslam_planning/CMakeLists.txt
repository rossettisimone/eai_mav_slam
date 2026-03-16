cmake_minimum_required(VERSION 3.0.2)
project(mavslam_planning)

add_compile_options(-std=c++14 -Wall -Wextra -pedantic -Werror -o3)

find_package(OCTOMAP REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(catkin REQUIRED COMPONENTS 
    roscpp
    tf2
    tf2_ros
    sensor_msgs
    octomap_msgs
    octomap_ros
    octomap_server
    dynamic_reconfigure)

generate_dynamic_reconfigure_options(
    cfg/parameters_server.cfg
)

catkin_package(
    INCLUDE_DIRS
        include
    CATKIN_DEPENDS
        roscpp
        tf2
        tf2_ros
        tf2_eigen
        sensor_msgs
        octomap_msgs
        octomap_ros
        octomap_server
        visualization_msgs)

include_directories(
    "./include"
    ${catkin_INCLUDE_DIRS}
    ${OCTOMAP_INCLUDE_DIRS}
    ${GTEST_INCLUDE_DIRS}
    SYSTEM ${EIGEN3_INCLUDE_DIRS}
    )

add_library(MavSlamPlannerLib STATIC
    include/point_types.h
    include/graph.hpp
    include/octomap_planner.hpp
    src/trajectory_planner.cpp
    src/octomap_planner.cpp
    )

target_link_libraries(MavSlamPlannerLib 
    ${catkin_LIBRARIES}
    ${OCTOMAP_LIBRARIES})

add_executable(planner_node src/planner_node.cpp)

target_link_libraries(planner_node 
MavSlamPlannerLib
${catkin_LIBRARIES}
${OCTOMAP_LIBRARIES})

#add_executable(test_octomap src/test_octomap.cpp)

#target_link_libraries(test_octomap
#    MavSlamPlannerLib
#    ${catkin_LIBRARIES}
#    ${OCTOMAP_LIBRARIES})


add_dependencies(planner_node ${PROJECT_NAME}_gencfg)

catkin_add_gtest(test_graph test/test_graph.cpp)
target_link_libraries(test_graph MavSlamPlannerLib ${catkin_LIBRARIES})

catkin_add_gtest(test_metrics test/test_metrics.cpp)
target_link_libraries(test_metrics MavSlamPlannerLib ${catkin_LIBRARIES})

