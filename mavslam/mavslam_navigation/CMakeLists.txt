cmake_minimum_required(VERSION 3.0.2)
project(mavslam_navigation)

add_compile_options(-std=c++14 -Wall -Wextra -pedantic -Werror -o3)

find_package(catkin REQUIRED COMPONENTS
    roscpp
    tf2
    tf2_ros
    nav_msgs
    geometry_msgs)

catkin_package(
    CATKIN_DEPENDS
        roscpp
        tf2
        tf2_ros
        nav_msgs
        geometry_msgs
)

include_directories(${catkin_INCLUDE_DIRS})

add_executable(odom_bridge src/odom_bridge_node.cpp)
target_link_libraries(odom_bridge ${catkin_LIBRARIES})