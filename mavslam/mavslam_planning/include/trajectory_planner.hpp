/**
 * trajectory_planner.hpp
 */

#pragma once

#include <vector>
#include <map>
#include <type_traits>

#include <eigen3/Eigen/Dense>
#include <octomap/octomap.h>

#include "point_types.h"

#include <iostream>

#include <string>

namespace mavslam {

    class MavTrajectoryPlanner {
        public:

        struct SamplingStrategy {
            // Sampling Strategy container
            
            // Boundaries for sampling range on every axis
            float max_range;
            float min_range;
            // Boundaries for yaw 
            float max_yaw;
            // Boundaries for height w.r.t. fixed_frame_id
            float max_height;
            float min_height;

            int no_samples;
            int no_frontiers;
            float occ_prob;
            float exploration_rate;


        };

        struct SamplingWeightStrategy {
            // Sampling Weight Strategy container
            // Weights to use during weighting process
            float w_goal;
            float w_goal_yaw;
            float w_entropy;
            float w_unexplored;
            // TODO
        };

        struct OCNodeCustom {
            octomap::point3d position;
            double size;
            double occupancy;

            OCNodeCustom(){}

            OCNodeCustom(const octomap::point3d &_position, const double &_size, const double &_occupancy):
                position(_position), size(_size), occupancy(_occupancy) {}
    
            friend bool operator==(const OCNodeCustom& lhs, const OCNodeCustom &rhs) {
                return rhs.position == lhs.position;
            }
        };

        struct PoseSample {
            Pose4DoF pose;
            float weight = 0.0f;
            float yaw_angle = 0.0f;
            bool clipped = false;

            PoseSample(){}

            PoseSample(const Pose4DoF &_pose, const float _weight):
                pose(_pose), weight(_weight), yaw_angle(0.0f), clipped(false) {}

            PoseSample(const Pose4DoF &_pose, const float &_weight, const float &_yaw_angle):
                pose(_pose), weight(_weight), yaw_angle(_yaw_angle), clipped(false) {}

            PoseSample(const Pose4DoF &_pose, const float &_weight, const float &_yaw_angle, const bool &_clipped):
                pose(_pose), weight(_weight), yaw_angle(_yaw_angle), clipped(_clipped) {}       
            
            PoseSample& operator=(const PoseSample &t) {
                pose = t.pose;
                weight = t.weight;
                yaw_angle = t.yaw_angle;
                clipped = t.clipped;
                return *this;
            }

            friend bool operator==(const PoseSample& lhs, const PoseSample &rhs) {
                return rhs.pose == lhs.pose;
            }
        };

        struct PlannerParams {
            // Minimum threshold to reach a goal/subgoal
            float max_goal_err_pos = 0.1; // [m]
            float max_goal_err_yaw = 0.01; // [rad]
        };

        struct MAVSpecs {

            float safe_range = 1.0f; // [m]

        };

        struct Camera {
            
            unsigned int height;
            unsigned int width;
            std::string distortion_model;
            Eigen::Matrix<double,5,1> D;
            Eigen::Matrix3d K;
            Eigen::Matrix3d R;
            Eigen::Matrix<double,3,4> P;
            unsigned int binning_x;
            unsigned int binning_y;
        };

        enum PlannerState{
            Steady=1, 
            ReachingSubGoal=2,
            AtSubGoal=3,
            GoalReached=4,
            OrientingSubGoal=5,
            AlignedSubGoal=6,
            };

        struct planner_cb_params {
            /**
             * planner_cb_params contains the payload for the planner's event callbacks
             */
            Trajectory4DoF new_samples; // List of new Pose4DoF(s) tested by the planner
            Pose4DoF subgoal; // The current subgoal
            std::vector<Pose4DoF> path_goal; // Computed path to goal from origin
        };
        
        MavTrajectoryPlanner(): _cb_map() {
            // Initialize _cb_map
            _cb_map[PlannerState::Steady] = nullptr;
            _cb_map[PlannerState::AtSubGoal] = nullptr;
            _cb_map[PlannerState::ReachingSubGoal] = nullptr;
            _cb_map[PlannerState::GoalReached] = nullptr;
            _cb_map[PlannerState::OrientingSubGoal] = nullptr;
            _cb_map[PlannerState::AlignedSubGoal] = nullptr;
        };
        
        // Copy constructor
        MavTrajectoryPlanner(const MavTrajectoryPlanner&) {}

        inline void setGoal(const Pose4DoF &goal){
            if (_goal_ptr == nullptr)
                _goal_ptr = new Pose4DoF(goal);    
            else 
                *_goal_ptr = goal;
            // Once a goal is set, use a finite state machine to traverse the environment towards the goal
            setState(PlannerState::AtSubGoal);

            if(_path_to_goal_ptr != nullptr){
                free(_path_to_goal_ptr);
                _path_to_goal_ptr = nullptr;
            }

        }

        inline void setMap(octomap::AbstractOcTree *map_ptr) {
            // Free old map if present
            if (_map != nullptr) {
                free(_map);
            }
            _map = map_ptr;
        }

        inline void setGroundPCL(octomap::AbstractOccupancyOcTree *map_ptr) {
            // Free old map if present
            if (_map_ground != nullptr) {
                free(_map_ground);
            }
            _map_ground = map_ptr;
        }


        inline void setCamera(const Camera &cam) {
            // Free old camera if present
            _camera_specs = cam;
        }

        

        inline SamplingStrategy& strategy() {return _strategy;}
        inline SamplingWeightStrategy& weights() {return _weights;}
        inline PlannerParams& params() {return _params;}
        inline Pose4DoF& pose() {return _pose_estimate;}
        inline Trajectory4DoF* path_ptr() {return _path_to_goal_ptr;}
        inline PlannerState& state() {return _state;} 
        inline MAVSpecs& specs() {return _specs;}
        inline Pose4DoF& camera() {return _camera2world;}

        using PlannerEventCbPtr = std::add_pointer<void(const planner_cb_params&)>::type;
        using NewSubGoalCbPtr = std::add_pointer<void(const PoseSample&)>::type;
        
        inline void subscribe_event(const PlannerState state, 
            const PlannerEventCbPtr &cb_ptr) {
            _cb_map[state] = cb_ptr;
        }

        inline NewSubGoalCbPtr& subgoal_cb() {
            return _new_subgoal_cb;
        }

        // Main loop routine
        void spin();
        
        protected:

        std::vector<PoseSample> goalBiasedSampling();

        std::vector<MavTrajectoryPlanner::PoseSample> frontierBiasedSampling();
        // Return local Pose4DoF around the current robot estimate
        Trajectory4DoF sampleLocal(const unsigned int num_samples);
        // Computes the weight associated to Pose4DoF sample pose
        void randomPose(Pose4DoF &sample);

        void cropPose(Pose4DoF &sample);

        bool collisionCheck(Pose4DoF &sample);

        float computeSampleWeight(const Pose4DoF &sample);
        
        float computeDirectionWeight(const Pose4DoF &sample);

        float computeDistanceWeight(const Pose4DoF &sample);

        float computeRangeWeight(const Pose4DoF &sample);

        Eigen::Matrix4f homogeneousTransform(const Pose4DoF &pose);

        bool isSampleInsideFOV(const Pose4DoF &sample);

        PoseSample getSubGoalOrientedPose();

        void setState(const PlannerState&);

        std::vector<OCNodeCustom> getOCTreeFrontier();

        std::map<int,std::vector<OCNodeCustom>> discretizeFrontier(std::vector<OCNodeCustom> &frontier);

        Trajectory4DoF getAStarPathToGoal();

        bool check_free_path(const octomap::OcTree *_map, const octomap::point3d &start, const octomap::point3d &end, unsigned int depth);

        SamplingStrategy _strategy;
        SamplingWeightStrategy _weights;
        PlannerParams _params;
        planner_cb_params _cb_params;
        MAVSpecs _specs;
        Camera _camera_specs;
        Pose4DoF _pose_estimate;
        Pose4DoF _camera2world;
        PoseSample _align_goal;
        Trajectory4DoF *_path_to_goal_ptr = nullptr;
        Pose4DoF *_goal_ptr = nullptr;
        Pose4DoF *_subgoal_ptr = nullptr;
        
        octomap::AbstractOcTree *_map = nullptr;
        octomap::AbstractOccupancyOcTree *_map_ground = nullptr;
        PlannerState _state = PlannerState::Steady;
        std::map<PlannerState, PlannerEventCbPtr> _cb_map;
        NewSubGoalCbPtr _new_subgoal_cb = nullptr;
        std::vector<PoseSample> _global_samples;
        
    }; 
}