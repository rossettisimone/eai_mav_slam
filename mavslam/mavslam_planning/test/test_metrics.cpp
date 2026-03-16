/**
 * test_metrics.cpp
 */

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <iostream>

#include "utils.hpp"
#include "point_types.h"

using namespace mavslam;

TEST(MavSlamPlanning, YawComputing) {
    Pose4DoF p1(Eigen::Vector3f(0, 0, 0), Eigen::Vector4f(0, 0, 0, 1));
    Pose4DoF p2(Eigen::Vector3f(1, 1, 0), Eigen::Vector4f(0, 0, 0, 1));
    Pose4DoF p3(Eigen::Vector3f(1, 1, 1), Eigen::Vector4f(0, 0, 0, 1));
    tf2::Quaternion q1;
    q1.setRPY(0, 0, math::deg2rad(90));
    Pose4DoF p4(Eigen::Vector3f(0, 1, 0), math::quat2vect(q1));

    ASSERT_EQ(math::computeDifferenceYaw(p1, p2), math::deg2rad(45));
    ASSERT_EQ(math::computeDifferenceYaw(p1, p2), math::deg2rad(45));
    ASSERT_EQ(math::computeDifferenceYaw(p4, p2), math::deg2rad(90));
    ASSERT_EQ(math::computeDifferenceYaw(p4, p3), math::deg2rad(90));
}

int main(int argc, char *argv[]) {
    testing::InitGoogleTest(&argc, argv);
    ros::init(argc, argv, "tester_metrics");

    ros::NodeHandle nh;
    return RUN_ALL_TESTS();
}