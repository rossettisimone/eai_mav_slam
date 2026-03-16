/**
 * viz.hpp
 */

#pragma once

#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "point_types.h"
#include "trajectory_planner.hpp"

namespace mavslam {
    namespace viz {
        
        enum VizMarkerType {VERTICES = 0, TRAJECTORY = 1, EDGES = 2};

        inline visualization_msgs::Marker samples2marker_nodes(const Trajectory4DoF &sample_vect, const std::string &frame, const std::string &ns, std::size_t &id) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = frame;
            marker.header.stamp = ros::Time();
            marker.ns = ns;
            marker.id = id++;
            marker.type = visualization_msgs::Marker::POINTS;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.orientation.w = 1;
            marker.scale.x = 0.05;
            marker.scale.y = 0.05;
            marker.color.a = 1.0;
            marker.color.g = 1.0;
            for (const auto &sample : sample_vect) {
                marker.points.push_back((geometry_msgs::Point)sample);
            }
            return marker;
        }

        inline visualization_msgs::Marker samples2marker_edges(const Trajectory4DoF &sample_vect, const Pose4DoF &src, const std::string &frame, const std::string &ns, std::size_t &id) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = frame;
            marker.header.stamp = ros::Time();
            marker.ns = ns;
            marker.id = id++;
            marker.type = visualization_msgs::Marker::LINE_LIST;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.orientation.w = 1;
            marker.scale.x = 0.01;
            marker.color.a = 1.0;
            marker.color.b = 1.0;
            for (const auto &sample : sample_vect) {
                marker.points.push_back(src);
                marker.points.push_back(sample);
            }
            return marker;
        }

        inline visualization_msgs::Marker samples2marker_trajectory(const Pose4DoF &src, const Pose4DoF &dst, const std::string &frame, const std::string &ns, std::size_t &id) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = frame;
            marker.header.stamp = ros::Time();
            marker.ns = ns;
            marker.id = id++;
            marker.type = visualization_msgs::Marker::LINE_LIST;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.orientation.w = 1;
            marker.scale.x = 0.03;
            marker.color.a = 1.0;
            marker.color.r = 1.0;
            marker.points.push_back(src);
            marker.points.push_back(dst);
            return marker;
        }
        
    }
}