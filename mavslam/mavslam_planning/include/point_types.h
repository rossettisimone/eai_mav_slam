/**
 * point_types.h
 */

#pragma once

#include <eigen3/Eigen/Dense>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Transform.h>
#include <geometry_msgs/Point.h>
#include <vector>
#include <octomap/octomap.h>

namespace mavslam {
    using Point3f = Eigen::Vector3f;
    
    struct Pose4DoF {
        Eigen::Vector3f position;
        Eigen::Vector4f orientation;

        Pose4DoF() {}
        Pose4DoF(const Eigen::Vector3f &_position) {position = _position;}
        Pose4DoF(const Eigen::Vector3f &_position, const Eigen::Vector4f _orientation) {
            position = _position;
            orientation = _orientation;
        }
        Pose4DoF(const Pose4DoF &_pose) {
            position = _pose.position;
            orientation = _pose.orientation;
        }
        Pose4DoF(const octomap::point3d &_position) {
            position.x() = _position.x();
            position.y() = _position.y();
            position.z() = _position.z();
            orientation.setZero();
        }
        Pose4DoF(const geometry_msgs::Point &_position, const geometry_msgs::Quaternion &_orientation) {
            position.x() = _position.x;
            position.y() = _position.y;
            position.z() = _position.z;
            orientation.x() = _orientation.x;
            orientation.y() = _orientation.y;
            orientation.z() = _orientation.z;
            orientation.w() = _orientation.w;
        }
        Pose4DoF(const geometry_msgs::Transform &_transform) {
            position.x() = _transform.translation.x;
            position.y() = _transform.translation.y;
            position.z() = _transform.translation.z;
            orientation.x() = _transform.rotation.x;
            orientation.y() = _transform.rotation.y;
            orientation.z() = _transform.rotation.z;
            orientation.w() = _transform.rotation.w;
        }

        Pose4DoF& operator=(const Pose4DoF &t) {
            position = t.position;
            orientation = t.orientation;
            return *this;
        }

        Pose4DoF& operator+=(const Pose4DoF &t) {
            // THIS IS SUPER ASSUMPTION
            // Quaternion subtraction is wrong i believe
            position += t.position;
            orientation += t.orientation;
            return *this;
        }

        friend Pose4DoF operator+(Pose4DoF lhs, const Pose4DoF rhs) {
            lhs += rhs;
            return lhs;
        }

        Pose4DoF& operator-=(const Pose4DoF &t) {
            // THIS IS SUPER ASSUMPTION
            // Quaternion subtraction is wrong i believe
            position -= t.position;
            orientation -= t.orientation;
            return *this;
        }

        friend Pose4DoF operator-(Pose4DoF lhs, const Pose4DoF rhs) {
            lhs -= rhs;
            return lhs;
        }

        friend bool operator==(const Pose4DoF &lhs, const Pose4DoF &rhs) {
            return (lhs.position - rhs.position).norm() < 0.01 &&
                (lhs.orientation - rhs.orientation).norm() < 0.01;
            //return lhs.position == rhs.position && lhs.orientation == rhs.orientation;
        }

        operator octomap::point3d() const {
            return octomap::point3d(position.x(), position.y(), position.z());
        }

        operator geometry_msgs::Point() const {
            geometry_msgs::Point p;
            p.x = position.x();
            p.y = position.y();
            p.z = position.z();
            return p;
        }

        
    };
    using Trajectory4DoF = std::vector<Pose4DoF>;
}