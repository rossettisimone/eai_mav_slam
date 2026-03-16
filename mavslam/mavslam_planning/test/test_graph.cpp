
#include <gtest/gtest.h>
#include <ros/ros.h>
#include <iostream>

#include "graph.hpp"
#include "trajectory_planner.hpp"

using namespace mavslam;

TEST(MavSlamPlanning, IntGraph) {
    using GraphInt = graph::Graph<int>;
    GraphInt q1;
    graph::add_node(q1, 1);
    graph::add_node(q1, 2);
    graph::add_node(q1, 3);
    graph::add_node(q1, 4);

    ASSERT_EQ(graph::search(q1, 1), true);
    ASSERT_EQ(graph::search(q1, 2), true);
    ASSERT_EQ(graph::search(q1, 5), false);
}

TEST(MavSlamPLANNING, PoseGraph) {
    using Pose = MavTrajectoryPlanner::PoseSample;
    using PoseGraph = graph::Graph<Pose>;
    PoseGraph q; 
    Pose p1(Pose4DoF(Eigen::Vector3f({0, 0, 0})), 24);
    Pose p2(Pose4DoF(Eigen::Vector3f({0, 3, 5})), 12);
    Pose p3(Pose4DoF(Eigen::Vector3f({0, 0, 5})), 10);
    
    graph::add_node(q, p1);
    graph::add_node(q, p2);

    ASSERT_EQ(graph::search(q, p1), true);
    ASSERT_EQ(graph::search(q, p2), true);
    ASSERT_EQ(graph::search(q, p3), false);

}

int main(int argc, char* argv[]) {
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "tester");
    
    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}
