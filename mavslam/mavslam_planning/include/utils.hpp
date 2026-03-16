/**
 * utils.hpp
 */

#pragma once

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Vector3.h"
#include "point_types.h"

#include "ros/ros.h"

namespace mavslam {
    namespace math {

        inline tf2::Quaternion vect2quat(const Eigen::Vector4f &src) {
            return tf2::Quaternion(src.x(), src.y(), src.z(), src.w());
        }

        inline tf2::Matrix3x3 quat2rot(const tf2::Quaternion &src) {
            return tf2::Matrix3x3(src);
        }

        inline tf2::Matrix3x3 vect2rot(const Eigen::Vector4f &src) {
            return quat2rot(vect2quat(src));
        }


        inline tf2::Vector3 vect2tfvect(const Eigen::Vector3f &src) {
            return  tf2::Vector3(src.x(), src.y(), src.z());
        }

        inline tf2::Vector3 ocvec2tfvect(const octomap::point3d &src) {
            return  tf2::Vector3(src.x(), src.y(), src.z());
        }

        inline Eigen::Vector4f quat2vect(const tf2::Quaternion &src) {
            return Eigen::Vector4f(src.getX(), src.getY(), src.getZ(), src.getW());
        }

        inline void quat2rpy(const tf2::Quaternion &q, double &roll, double &pitch, double &yaw) {
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        }

        inline float quat2yaw(const tf2::Quaternion &q) {
            double _r, _p, _y;
            quat2rpy(q, _r, _p, _y);
            return _y;
        }

        inline tf2::Quaternion yaw2quat(const float yaw) {
            tf2::Quaternion q;
            q.setRPY(0., 0., yaw);
            return q;
        }

        inline float deg2rad(const float deg) {
            return deg * M_PI / 180;
        }

        inline float computeDifferenceYaw(const Pose4DoF &lhs, const Pose4DoF &rhs) {
            // Compute rhs position wrt lhs frame
            float yaw = 0.f;
 
            if (lhs.position!=rhs.position)
            { // yaw difference between vectors
                tf2::Vector3 rhs_dir = vect2rot(lhs.orientation).transpose() * 
                    (tf2::Vector3(vect2tfvect(rhs.position)) - tf2::Vector3(vect2tfvect(lhs.position)));
                // Set rhs_dir.z to 0 to project the direction on XY plane
                rhs_dir.setZ(0);
                rhs_dir = rhs_dir.normalize();
                // Compute angle (yaw) between 
                yaw = tf2::Vector3(1, 0, 0).angle(rhs_dir);
            }
            else
            { // yaw difference of two terns
                // tf2::Quaternion q_r = math::vect2quat(rhs.orientation) * math::vect2quat(lhs.orientation).inverse();
                // double r, p, yaw;
                // tf2::Matrix3x3(q_r).getRPY(r, p, yaw);
                tf2::Vector3 lhs_x = math::vect2rot(lhs.orientation).getColumn(0);
                tf2::Vector3 rhs_x = math::vect2rot(rhs.orientation).getColumn(0);
                lhs_x.setZ(0);
                rhs_x.setZ(0);
                lhs_x = lhs_x.normalize();
                rhs_x = rhs_x.normalize();
                yaw = lhs_x.angle(rhs_x);
            }
            return yaw;
        }
    }
}