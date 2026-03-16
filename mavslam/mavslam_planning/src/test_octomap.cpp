/**
 * test_octomap.cpp
 */

#include <iostream>
#include <unordered_map>

#include "octomap_planner.hpp"
#include "point_types.h"
#include "viz.hpp"

#include <ros/ros.h>
#include <octomap/octomap.h>
#include <octomap/ColorOcTree.h>
#include <octomap_msgs/conversions.h>
#include <octomap_msgs/Octomap.h>
#include <visualization_msgs/Marker.h>





int main(int argc, char *argv[]) {
    ros::init(argc, argv, "test_octomap");
    ROS_INFO("test_octomap started.");
    ros::NodeHandle nh("~");
    std::string octo_bin;

    nh.param<std::string>("octo_bin", octo_bin, "");

    if (octo_bin == "") {
        ROS_ERROR("passed using an invalid path");
        return -1;
    }

    ROS_INFO("Opening octo_bin: %s", octo_bin.c_str());
    octomap::AbstractOcTree* tree_load = octomap::AbstractOcTree::read(octo_bin);
    octomap::ColorOcTree *tree = dynamic_cast<octomap::ColorOcTree*>(tree_load);

    ros::Publisher pub_octo = nh.advertise<octomap_msgs::Octomap>("/octo_full", 10);
    ros::Publisher pub_viz = nh.advertise<visualization_msgs::Marker>("/viz_marker", 10);
    


    bool load_ok = tree->read(octo_bin);
    if (load_ok)
        ROS_INFO("oc_tree size: %lu", tree_load->size());
    else {
        ROS_ERROR("Could not open %s", octo_bin.c_str());
        return -1;
    }

    octomap::point3d start = octomap::point3d(5, 0, 0.1);
    octomap::point3d end = octomap::point3d(-0, -15, 0.1);

    octomap::ColorOcTreeNode *start_query = tree->search(start, 14); // depth 14 = 0.2m voxel
    octomap::ColorOcTreeNode *end_query = tree->search(end, 14);

    if (start_query != nullptr)
        std::cerr << "start query:" << start_query->getOccupancy() << std::endl;
    else 
        std::cerr << "start query: unknown" << std::endl;
    if (end_query != nullptr)
        std::cerr << "end query:" << end_query->getOccupancy() << std::endl;
        else 
        std::cerr << "end query: unknown" << std::endl;

    
    std::cerr << "start: (" << start.x() << ", " << start.y() << ", " << start.z() << ")" << std::endl;
    std::cerr << "goal: (" << end.x() << ", " << end.y() << ", " << end.z() << ")" << std::endl;
    std::unordered_map<octomap::point3d, octomap::point3d> came_from;
    std::unordered_map<octomap::point3d, float> cost_so_far;
    octomap::point3d best_reach;
    mavslam::octo::search_astar(tree, start, end, best_reach, came_from, cost_so_far);
    std::vector<octomap::point3d> path;


    if (best_reach == end) {
        ROS_INFO("Goal reached.");
        path = mavslam::octo::reconstruct_astar(came_from, start, end);
        for (const auto p : path) {
            std::cerr << "(" << p.x() << ", " << p.y() << ", " << p.z() << ")" << std::endl;
            std::cerr << "\tV" << std::endl;
        } 
    } else {
        ROS_INFO("Goal not reached, min distance path:");
        path = mavslam::octo::reconstruct_astar(came_from, start, best_reach);
        for (const auto p : path) {
            std::cerr << "(" << p.x() << ", " << p.y() << ", " << p.z() << ")" << std::endl;
            std::cerr << "\tV" << std::endl;
        }
    }    

    
    // VIZ shit    
    // Convert path in std::vector<Pose4DoF>
    mavslam::Trajectory4DoF path_cast;
    for (const auto point : path)
        path_cast.push_back(mavslam::Pose4DoF(point));

    

    ros::Rate r(1);
    unsigned long viz_id = 0;
    while(ros::ok()) {
        ros::spinOnce();
        octomap_msgs::Octomap octo_msg;
        octomap_msgs::binaryMapToMsg(*tree, octo_msg);
        octo_msg.header.frame_id = "map";
        pub_octo.publish(octo_msg);
        visualization_msgs::Marker marker_msg = mavslam::viz::samples2marker_nodes(path_cast, "map", "path", viz_id);
        marker_msg.scale.x = .5;
        marker_msg.scale.y = .5;
        marker_msg.color.r = 1;
        marker_msg.color.g = 0;
        pub_viz.publish(marker_msg);
        
        r.sleep();
    }
    


    return 0;
}