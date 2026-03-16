/**
 * trajectory_planner.cpp
 */

#include "trajectory_planner.hpp"
#include "octomap_planner.hpp"
#include "utils.hpp"
#include <cmath>
#include <iostream>

#include<eigen3/Eigen/Geometry>


namespace mavslam {

    Trajectory4DoF MavTrajectoryPlanner::sampleLocal(const unsigned int num_samples) {
        // Sample locally around the _pose_estimate
        Trajectory4DoF pose_vect;

        //  Pose4DoF sample = *_goal_ptr;

        //  cropPose(sample);

        //  if (!collisionCheck(sample)) // check for collision

        //      pose_vect.push_back(sample);

        for (unsigned int i=0; i < num_samples; ++i){
            
            Pose4DoF sample = _pose_estimate; // initialize sample with robot pose

            randomPose(sample); // get new coherent sample

            if (!collisionCheck(sample)) // check for collision 

                pose_vect.push_back(sample);

            // TODO: Augment sampling with orientation (change only yaw)
            
            // isSampleInsideFOV(sample); // TODO turn to reach?

        }

        return pose_vect;
    }

    void MavTrajectoryPlanner::randomPose(Pose4DoF &sample) { // TODO: Augment sampling with orientation (change only yaw)
        /*
        This function produces random sample in the position space (x,y,z),
        actually it produces samples which lies within the spherical shell
        which sourround the MAV position, furthermore it prevent from sampling
        out of the heigh bounds, clipping accordingly on the z axis and saturating
        the other components in order to preserve vector norms (thus avoid sampling 
        too long or too short vectors which are out of the security ranges in which
        the MAV can actually see).
        Input:
            sample (Pose4DoF) : the initial pose in configuration space representing
            position and orientation of the robot
        */
        Eigen::Vector3f pose_offset = Eigen::Vector3f::Random(); // offset components in [-1,1]

        pose_offset *= _strategy.max_range; // now components in [-max_range,max_range]

        sample.position += pose_offset; // sum to current position

        cropPose(sample);

    }

    void MavTrajectoryPlanner::cropPose(Pose4DoF &sample) {

        // clip new pose offset norm in [min_range,max_range] -> spherical shell
        if ((sample.position - _pose_estimate.position).norm() < _strategy.min_range) // clip vector norm at min_range if lower
        {
            sample.position = _pose_estimate.position + sample.position.normalized() * _strategy.min_range;
        } 
        else if ((sample.position  - _pose_estimate.position).norm() > _strategy.max_range) // clip vector norm at max_range if higher
        {
            sample.position = _pose_estimate.position + sample.position.normalized() * _strategy.max_range;
        }

        // clip new z in [min_height,max_height]
        if (sample.position.z() > _strategy.max_height) // if new z is greater than max_height
        {
            sample.position.z() = _strategy.max_height;
        }
        else if (sample.position.z() < _strategy.min_height) // if new z is lower than max_height
        {
            sample.position.z() = _strategy.min_height;
        }

        // clipping may affect the sample norm, thus fix z and reduce or saturate other components
        // if (sample.position.z() > _strategy.max_height || sample.position.z() < _strategy.min_height){
        //     float n = (sample - _pose_estimate).position.norm();
        //     float x = (sample - _pose_estimate).position.x();
        //     float y = (sample - _pose_estimate).position.y();
        //     float z = ((sample.position.z() > _strategy.max_height) ? _strategy.max_height : _strategy.min_height) - _pose_estimate.position.z();
        //     z = std::min(std::max(z,_strategy.min_range),_strategy.max_range);
        //     float s = std::sqrt((n*n-z*z)/(x*x+y*y));
        //     sample.position.x() = x*s + _pose_estimate.position.x();
        //     sample.position.y() = y*s + _pose_estimate.position.y();
        //     sample.position.z() = z + _pose_estimate.position.z();
        // }
    }

    bool MavTrajectoryPlanner::collisionCheck(Pose4DoF &sample) {
        /*
        This function check if a ray starting from the current MAV position
        to the sample position collides some obstacle cells or unknown cells
        within the octree. If a sample collides an obstacle cell but the 
        direction is still good for minor distances it computes a nearer sample.
        Input:
            collision (bool) : return true if a collision happens false otherwise
        */
        bool collision = false;

        // Check map for refinements 
        if (_map != nullptr) // if octomap exists
        {
            octomap::OcTree *map = (octomap::OcTree*)_map;
            octomap::point3d origin = (octomap::point3d) _pose_estimate;
            octomap::point3d samp = (octomap::point3d) sample;
            octomap::point3d direction = (octomap::point3d) samp - origin; // Does not need to be normalized. 
            octomap::point3d end = (octomap::point3d) samp; // will store the hitted center of voxels
            bool ignoreUnknownCells = true; // whether unknown cells are ignored (= treated as free). If false (default), the raycast aborts when an unknown cell is hit and returns false.  
            double maxRange = (double) _strategy.max_range + _specs.safe_range; // Maximum range after which the raycast is aborted (<= 0: no limit, default -1.0)

            if (map->castRay(origin, direction, end, ignoreUnknownCells, maxRange)) // true if an occupied cell was hit, false if the maximum range or octree bounds are reached, or if an unknown node was hit. 
            {
                octomap::point3d intersection = samp; // The entry point of the ray into the voxel, on the voxel surface. 
                float delta = 0.f; // A small increment to avoid ambiguity of beeing exactly on a voxel surface. A positive value will get the point out of the hit voxel, while a negative valuewill get it inside. 
                bool intersect = map->getRayIntersection(origin,direction,end,intersection,delta); // Whether or not an intesection point has been found. Either, the ray never cross the voxel or the ray is exactly parallel to the only surface it intersect. 
                
                if ( !intersect ) { intersection = end; }

                if ((intersection - origin).norm() < (samp - origin).norm() + _specs.safe_range) // check if intersection is nearer sample wrt current pose
                {
                    collision = true; // occupied position
                    std::cout << "COLLISION: " << sample.position.transpose() << std::endl;
                    // collision
                    // if ((intersection - origin).norm() - _strategy.min_range > _specs.safe_range) // if end is far enough reduce the norm of the current sample and keep the direction
                    // {
                    //     //std::cout << "sample [" << sample.position.transpose() << "]: scale=[";
                    //     samp = origin + direction.normalized() * _strategy.min_range; // recover direction
                    //     sample.position = Pose4DoF(samp).position;
                    //     //std::cout << sample.position.transpose() << "]" << std::endl;
                    // }
                    // else
                    // {
                    //     //std::cout << "sample [" << sample.position.transpose() << "]: collision=[" << Pose4DoF(intersection).position.transpose() << "]" << std::endl;
                    //     collision = true; // occupied position
                    // }     
                }
            }
            else
            {
                unsigned int depth = 14; // depth = 0 search in the full tree (16)
                octomap::OcTreeNode *oc_query = map->search(end, depth);
                if (oc_query)
                {
                    if ((end - origin).norm() < (samp - origin).norm() + _specs.safe_range) // check if intersection is nearer sample wrt current pose
                    {
                        collision = true; // occupied position    
                        std::cout << "COLLISION: " << sample.position.transpose() << std::endl;
                    }
                    //le.position.transpose() << "]: oc-query=" << oc_query->getOccupancy() << std::endl;
                }
                else 
                {
                    // unknown point, moves oly if inside fov
                    if(!isSampleInsideFOV(sample))
                        collision=true;
                    //std::cout << "sample [" << sample.position.transpose() << "]: oc-query=unknown" << std::endl; // unknown (free until further exploration) - keep sample
                }
            }
        }
        if (!collision){ // one more check
            octomap::point3d start = octomap::point3d(std::min(_pose_estimate.position.x(),sample.position.x()),std::min(_pose_estimate.position.y(),sample.position.y()),std::min(_pose_estimate.position.z(),sample.position.z()));
            octomap::point3d end = octomap::point3d(std::max(_pose_estimate.position.x(),sample.position.x()),std::max(_pose_estimate.position.y(),sample.position.y()),std::max(_pose_estimate.position.z(),sample.position.z()));
            if (!check_free_path((octomap::OcTree*)_map, start, end, 14)) {collision=true;}
        }

        if (!collision){ // one more check
            octomap::point3d safe_range = octomap::point3d(1.f,1.f,1.f).normalize()*_specs.safe_range;
            octomap::point3d point = (octomap::point3d) sample;
            if (!check_free_path((octomap::OcTree*)_map, point-safe_range, point+safe_range, 14)) {collision=true;}
        }
        

        // start.z()=0.f;
        // end.z()=0.f;
        // start = start.normalize();
        // end = end.normalize();
        // float angle = start.angleTo(end);
        // start = (octomap::point3d)_pose_estimate;
        // range = octomap::point3d(1.f,1.f,1.f);

        // if (std::abs(angle)>=M_PI/2 && !check_free_path((octomap::OcTree*)_map, start-range, start+range,0)){collision=true;}

        return collision;

    }

    bool MavTrajectoryPlanner::check_free_path(const octomap::OcTree *_map, const octomap::point3d &start, const octomap::point3d &end, unsigned int depth=14) {
        std::vector<octomap::point3d> neighbors;
        bool free = true;
        for (octomap::OcTree::leaf_bbx_iterator it = _map->begin_leafs_bbx(start, end, depth),
                end=_map->end_leafs_bbx(); it != end; ++it) {
            //std::cout<<"OK1111.."<<std::endl;
            neighbors.push_back(it.getCoordinate());
            // break;
        }
        if (neighbors.size()!=0){ free = false; }
        std::cout<<"free: "<< free <<std::endl;
        return free;   
    }

    float MavTrajectoryPlanner::computeSampleWeight(const Pose4DoF &sample) {

        float weight=0.0f;

        if (_goal_ptr != nullptr) {
            float w_global_goal_distance = (1.0 - computeDistanceWeight(sample));
            weight += _weights.w_goal_yaw * computeDirectionWeight(sample);
            weight += _weights.w_goal * computeDistanceWeight(sample);
            weight +=  w_global_goal_distance * computeRangeWeight(sample); // going towards the goal the 'stay within range intervals' is no more important (small steps).
            weight /= (_weights.w_goal_yaw + _weights.w_goal + w_global_goal_distance); // normalize the resultant weights in [0,1], the small constant avoid any mistake with the user input
        }

        return weight;
    }

    float MavTrajectoryPlanner::computeDistanceWeight(const Pose4DoF &sample) {
        // This function computes the weights in [0,1] range,
        // it promotes samples which reduce the error from the goal
        float weight = 0.f;
        if (_goal_ptr != nullptr) {
            // 1. compute the error norm of the vector sample ----> goal
            float sample_to_goal_error = (_goal_ptr->position - sample.position).norm();
            // 2. exponential weight, if error norm = 0, weight = 1, if error norm = inf, weight = 0
            weight = std::exp(-sample_to_goal_error); // scaling factor of 20, points in ramge [0,20] have weight [1,0.34..], exponential reduction..
        }
        return weight;
    }

    float MavTrajectoryPlanner::computeDirectionWeight(const Pose4DoF &sample) {
        // This function computes the weights in [0,1] range,
        // it promotes samples directed towards the goal.
        // NOTE it does not consider any distances
        //
        //     goal
        //      1.0
        // 0.5 robot 0.5
        //      0.0
        //
        float weight = 0.f;
        if (_goal_ptr != nullptr) {
            // 1. compute direction current ----> goal
            Eigen::Vector3f from_mav_to_goal = (_goal_ptr->position - _pose_estimate.position).normalized();
            // 2. compute direction current ----> sample
            Eigen::Vector3f from_mav_to_sample = (sample.position - _pose_estimate.position).normalized();
            // 3. compute cosine (in [-1,1]) using dot product (a.dot(b) = |a|*|b|*cos(theta), theta is the angle between)
            float cosine_similarity = from_mav_to_goal.dot(from_mav_to_sample);
            // 4. compute cosine similarity (in [0,1]) and assign weight
            weight = (cosine_similarity + 1.f) * 0.5f;
        }
        return weight;
    }

    float MavTrajectoryPlanner::computeRangeWeight(const Pose4DoF &sample) {
        // This function computes the weights in [0,1] range,
        // it promotes samples farer from the boundaries of the
        // sampling ranges in [max_range, min_range], thus closer to
        // (max_range + min_range) / 2
        float weight = 0.f;
        if (_goal_ptr != nullptr) {
            // 1. compute norm of the vector current ----> sample
            float mav_to_sample_range = (sample.position - _pose_estimate.position).norm();
            // 2. compute mid range
            float mid_range =  (_strategy.max_range +  _strategy.min_range) * 0.5f;
            // 3. compute weight (in [0,1]) and assign
            weight = (mav_to_sample_range - mid_range) / (_strategy.max_range -  _strategy.min_range);
            // 4. compute the square
            weight = weight * weight;
        }
        return weight;
    }

    std::vector<MavTrajectoryPlanner::PoseSample> MavTrajectoryPlanner::goalBiasedSampling(){

        Trajectory4DoF samples = sampleLocal(_strategy.no_samples);
        std::vector<PoseSample> local_samples;
        for (const auto &sample : samples) {
            // Load samples in _cb_params.new_samples
            _cb_params.new_samples.push_back(sample);
            local_samples.push_back(PoseSample(sample, 
                                    computeSampleWeight(sample), 
                                    math::computeDifferenceYaw(_pose_estimate, sample)));
        }
        return local_samples;
    }

    void MavTrajectoryPlanner::setState(const PlannerState& new_state) {
        _state = new_state;
    }

    void MavTrajectoryPlanner::spin() {
        static PlannerState _sl_state = state(); // start_loop state
        // During spin, check the planner state
        switch(_state) {
            case PlannerState::Steady: {
                // TODO
                //std::cerr << "Steady" << std::endl;
                break;
            }
            case PlannerState::ReachingSubGoal: {
                //std::cerr << "ReachingSubGoal" << std::endl;
                // Compute coordinate error
                const auto pose_error = (*_subgoal_ptr - _pose_estimate).position.norm();
                // std::cerr << "subgoal= " << _subgoal_ptr->position.transpose() << std::endl;
                // TODO (yaw error)
                //const auto yaw_error = ...;
                if (pose_error < _params.max_goal_err_pos) {
                    // SubGoal is reached
                    _state = PlannerState::AtSubGoal;
                }    
                break;
            }
            case PlannerState::AtSubGoal: {
                //std::cerr << "AtSubGoal" << std::endl;
                // Verify if _pose_estimate is close to _goal
                const auto pose_error = (_pose_estimate - *_goal_ptr).position.norm();
                std::cout << "AtSubGoal: pose_error = " << pose_error << std::endl;
                if (pose_error < _params.max_goal_err_pos) {
                    // Goal is reached
                    _state = PlannerState::GoalReached;
                    break;
                }

                if (pose_error < _strategy.max_range && !collisionCheck(*_goal_ptr)) {
                    // If no obstacle is between mav and goal, directly reach it
                    _subgoal_ptr = new Pose4DoF(*_goal_ptr);
                    // Load new sample in the _cb_params struct
                    _cb_params.new_samples.push_back(*_subgoal_ptr);
                } else {
                    // Otherwise locally sample around the mav

                    // Empty the previous _cb_params.new_samples
                    _cb_params.new_samples.clear();


                    std::vector<PoseSample> local_samples;
                    while(local_samples.size()==0){ // if list is void (all samples in collision) subgoal the previous

                        std::vector<PoseSample> goal_biased_samples = goalBiasedSampling();
                        std::vector<PoseSample> frontier_biased_samples = frontierBiasedSampling();

                        for (unsigned int i = 0; i < goal_biased_samples.size(); i++) {
                            PoseSample sample = goal_biased_samples[i];
                            sample.weight *= std::min(1.f,std::max(1.f - _strategy.exploration_rate, 0.f));
                            local_samples.push_back(sample);
                            _cb_params.new_samples.push_back(sample.pose);  
                        }
                        for (unsigned int i = 0; i < frontier_biased_samples.size(); i++) {
                            PoseSample sample = frontier_biased_samples[i];
                            sample.weight *= std::min(1.f,std::max(_strategy.exploration_rate, 0.f));
                            local_samples.push_back(sample);
                            _cb_params.new_samples.push_back(sample.pose);  
                        }
                        // Find the best sample
                        if (local_samples.size()>0){
                            auto subgoal_it = std::max_element(local_samples.begin(), local_samples.end(),
                                                            [] (PoseSample const &lhs, PoseSample const &rhs) {
                                                                return lhs.weight < rhs.weight;});
                            if (_subgoal_ptr != nullptr) {
                                *_subgoal_ptr = subgoal_it->pose;
                            } else {
                                _subgoal_ptr = new Pose4DoF(subgoal_it->pose);
                            }
                        }
                        
                    }
                }

                _cb_params.subgoal = *_subgoal_ptr;

                _align_goal = getSubGoalOrientedPose();

                _subgoal_ptr->orientation = _align_goal.pose.orientation;

                // Call new_subgoal routine
                if (_new_subgoal_cb != nullptr) {
                    _state = PlannerState::OrientingSubGoal;
                    _new_subgoal_cb(PoseSample(_align_goal.pose, 0.));
                }

                break;
            }
            case PlannerState::GoalReached: {
                //std::cerr << "GoalReached" << std::endl;
                Trajectory4DoF pathToGoal = getAStarPathToGoal();
                // Clear path_to_goal
                _cb_params.path_goal.clear();
                _cb_params.path_goal = pathToGoal;
                _state = PlannerState::Steady;
                break;
            }
            case PlannerState::OrientingSubGoal: {
                //std::cerr << "OrientingSubGoal" << std::endl;
                // Compute difference between current estimate orientation and _align_goal orientation
                // tf2::Quaternion q_r = math::vect2quat(_align_goal.orientation) * math::vect2quat(_pose_estimate.orientation).inverse();
                // double r, p, y;
                // tf2::Matrix3x3(q_r).getRPY(r, p, y);
                //std::cerr << "Yaw=" << y << std::endl;
                // Error threshold reached
                // Now that we have a subgoal, order the mav to aim towards it
                _align_goal.pose.position = _pose_estimate.position;
                if (abs(math::computeDifferenceYaw(_pose_estimate,_align_goal.pose)) < _params.max_goal_err_yaw) {
                    if(_align_goal.clipped){
                        _align_goal = getSubGoalOrientedPose();
                        _subgoal_ptr->orientation = _align_goal.pose.orientation;
                        _new_subgoal_cb(PoseSample(_align_goal.pose, 0.));
                    }
                    else{
                        _state = PlannerState::AlignedSubGoal;
                    }
                }
                break;
            }
            case PlannerState::AlignedSubGoal: {
                //std::cerr << "AlignedSubGoal" << std::endl;
                // Since target is aligned, check if collisions happen between _state_estimate and _subgoal_ptr
                
                if (!collisionCheck(*_subgoal_ptr)) {
                    if (_new_subgoal_cb != nullptr) {
                        _state = PlannerState::ReachingSubGoal;
                        _new_subgoal_cb(PoseSample(*_subgoal_ptr, 0.));
                    }
                } else {
                    _state = PlannerState::AtSubGoal;
                }
                break;
            }
        }
        // Call registered cb if possible
        if (_state != _sl_state && _cb_map[_sl_state] != nullptr) {
            _cb_map[_sl_state](_cb_params);
        }
        _sl_state = _state;
    }

    Eigen::Matrix4f MavTrajectoryPlanner::homogeneousTransform(const Pose4DoF &pose) {
        /*
        This function implement the conversion of a pose
        into homogeneous coordinates.
        Returns:
            T (Eigen::Matrix4f) : a 4X4 matrix representing the
            transformation matrix. 
        */
        Eigen::Vector4f o = pose.orientation;
        Eigen::Quaternionf q = Eigen::Quaternionf(o.w(),o.x(),o.y(),o.z());
        Eigen::Matrix3f R = q.normalized().toRotationMatrix();
        Eigen::Matrix4f T = Eigen::Affine3f(Eigen::Translation3f(pose.position)).matrix();
        T.block(0,0,3,3) = R;
        return T;
    }

    bool MavTrajectoryPlanner::isSampleInsideFOV(const Pose4DoF &sample){
        /*
        This method returns True if a given sample lies in the FOV of the camera;
        False otherwise.
        
        First transform the 3D point from world space to camera space then
        given a 3D point [X Y Z]', the projection (x, y) of the point onto
        the rectified image is given by:
        [u v w]' = P * [X Y Z 1]'
        x = u / w
        y = v / w
        Return:
            inside (bool) : True if sample lies in the FOV, False otherwise.
        */


        bool inside = false;

        Eigen::Matrix4f world2camera = homogeneousTransform(_camera2world); // get the world transformation matrix w.r.t the camera

        Eigen::Vector4f sample2camera = world2camera * Eigen::Vector4f(sample.position.x(),sample.position.y(),sample.position.z(),1.f);

        Eigen::Vector3f projectedSample = _camera_specs.P.cast<float>() * sample2camera;

        float x = projectedSample.x() / projectedSample.z();
        float y = projectedSample.y() / projectedSample.z();

        if (projectedSample.z() > 0.f)
        {
            if (std::abs(x) < _camera_specs.width/2 || std::abs(y) < _camera_specs.height/2)
                inside = true;
            else
                inside = false;
        }
        else
            inside = false;
        
        //std::cout << "sample [" << sample.position.transpose() << "]: fov=" << ((inside) ? "inside" : "outside") << std::endl;

        return inside;

    }

    MavTrajectoryPlanner::PoseSample MavTrajectoryPlanner::getSubGoalOrientedPose() {
        float subgoal_yaw = math::computeDifferenceYaw(_pose_estimate, *_subgoal_ptr);
        tf2::Matrix3x3 mav_R = math::vect2rot(_pose_estimate.orientation);
        tf2::Matrix3x3 subgoal_R;
        bool clipped = std::abs(subgoal_yaw) > _strategy.max_yaw;
        subgoal_yaw = ((subgoal_yaw >= 0) - (subgoal_yaw < 0)) * std::min(_strategy.max_yaw, std::abs(subgoal_yaw));
        subgoal_R.setRPY(0, 0, subgoal_yaw);
        mav_R *= subgoal_R;
        // convert mav_R into quaternion and set to intermediate_subgoal and subgoal
        double _roll, _pitch, _yaw;
        std::map<float, double> error_yaw_map;
        tf2::Quaternion mav_quat;
        // euler to rpy returns 2 solutions (positive and negative yaw)
        for (int i=1;i<=2;i++){
            mav_R.getRPY(_roll, _pitch, _yaw, i);
            mav_quat.setRPY(0, 0, _yaw);
            Pose4DoF next_pose = _pose_estimate;
            next_pose.orientation = math::quat2vect(mav_quat);
            float error_yaw = math::computeDifferenceYaw(next_pose, *_subgoal_ptr);
            error_yaw_map[error_yaw] = _yaw;
            // std::cout<< "key: " << error_yaw << " -> value: " << _yaw << std::endl;
        }       
        // std::cout<< "minkey: " << error_yaw_map.begin()->first << " -> minvalue: " << error_yaw_map[error_yaw_map.begin()->first] << std::endl;
        mav_quat.setRPY(0, 0, error_yaw_map[error_yaw_map.begin()->first]); // maps are sorted by key and the Comparator sort by minimum
        Pose4DoF pose = _pose_estimate;
        pose.orientation = math::quat2vect(mav_quat);
        cropPose(pose);
        PoseSample posesample = PoseSample(pose, 0.f, 0.f, clipped);
        return posesample;
    }

    std::vector<MavTrajectoryPlanner::OCNodeCustom> MavTrajectoryPlanner::getOCTreeFrontier(){

        std::vector<OCNodeCustom> frontier;
        if (_map != nullptr) // if octomap exists
        {
            octomap::OcTree *tree = (octomap::OcTree*)_map;
            // ROS_INFO("Octomap has occupancy probability: %f\n", tree->getOccupancyThres());
            // tree->getOccupancyThres(_strategy.occ_prob);
            // ROS_INFO("Octomap has occupancy probability: %f\n", tree->getOccupancyThres());

            for(octomap::OcTree::leaf_iterator it = tree->begin_leafs(),
                    end=tree->end_leafs(); it!= end; ++it)
            {
                // collect frontier
                if (it->getOccupancy() <= _strategy.occ_prob)
                    frontier.push_back(OCNodeCustom(it.getCoordinate(),it.getSize(),it->getOccupancy()));

            }
        }
        std::cout << "Frontier size : " << frontier.size() << std::endl;

        return frontier;
    }

    std::map<int,std::vector<MavTrajectoryPlanner::OCNodeCustom>> MavTrajectoryPlanner::discretizeFrontier(std::vector<OCNodeCustom> &frontier){
        std::map<int,std::vector<OCNodeCustom>> group_by_discrete_direction;
        tf2::Matrix3x3 rotation = math::vect2rot(_pose_estimate.orientation).transpose();
        tf2::Vector3 position = math::vect2tfvect(_pose_estimate.position);
        for (auto &node : frontier) {
            tf2::Vector3 dir = rotation * (math::ocvec2tfvect(node.position) - position);
            dir.setZ(0); // Set rhs_dir.z to 0 to project the direction on XY plane
            dir = dir.normalize();
            float yaw = ((dir.getY()>=0)-(dir.getY()<0)) * tf2::Vector3(1, 0, 0).angle(dir); // Compute angle (yaw) between 
            yaw = (yaw > 0) ? yaw : 2 * M_PI + yaw; // range [0,2*pi]
            int discrete_interval = (int) std::truncf(yaw/(2*M_PI)*_strategy.no_frontiers); // range [0,_strategy.no_frontiers-1]
            group_by_discrete_direction[discrete_interval].push_back(node);
        }
        return group_by_discrete_direction;
    }

    std::vector<MavTrajectoryPlanner::PoseSample> MavTrajectoryPlanner::frontierBiasedSampling(){

        std::vector<OCNodeCustom> frontier = getOCTreeFrontier();

        std::map<int,std::vector<OCNodeCustom>> frontier_map = discretizeFrontier(frontier);

        unsigned int total_nodes = frontier.size();

        std::vector<PoseSample> frontier_biased;
        if (frontier_map.size()>0){
            for (auto it = frontier_map.begin(); it != frontier_map.end(); ++it){
                octomap::point3d positon_mean =  octomap::point3d(0.f,0.f,0.f);
                unsigned int nodes = it->second.size(); 
                double volume_sum = 0; // always>0 otherwise there would be no (key,value) pair
                double weighted_entropy = 0;
                for (auto & ti : it->second){
                    volume_sum += ti.size; // volumes 
                    positon_mean += (ti.position * ti.size); 
                    float occ_prob = ti.occupancy;
                    weighted_entropy += ti.size*(-occ_prob*std::log(occ_prob)-(1.0-occ_prob)*std::log(1.0-occ_prob)); // entropy for 2 states
                }
                positon_mean /= volume_sum;
                float entropy_utility = (weighted_entropy / volume_sum) * (nodes / total_nodes);
                float distance_utility = std::exp(-positon_mean.distance(_pose_estimate)); // 20.0 modulates samples within 20 meters range have weight [1,0.34]
                float weight = _weights.w_entropy * entropy_utility;
                weight +=  _weights.w_unexplored * distance_utility;
                weight /= (_weights.w_entropy+_weights.w_unexplored);
                Pose4DoF sample = Pose4DoF(positon_mean);
                cropPose(sample); // stay within mav ranges but keeps direction
                if (!collisionCheck(sample)){ // check for collision
                    frontier_biased.push_back(PoseSample(sample, 
                                            weight, 
                                            math::computeDifferenceYaw(_pose_estimate, sample)));
                }
            }
        }
        
        return frontier_biased;
    }

    Trajectory4DoF MavTrajectoryPlanner::getAStarPathToGoal(){
        // TODO
        Trajectory4DoF path;
        std::vector<octomap::point3d> path_temp;

        if (_map != nullptr) // if octomap exists
        {
            std::cout<<"Octomap size: "<<_map->size()<<std::endl;
            // It will automatically use std::hash<octomap::point3d> as defined above for the hash value calculations
            std::unordered_map<octomap::point3d, octomap::point3d> came_from;
            std::unordered_map<octomap::point3d, float> cost_so_far;

            //octomap::OcTree *tree = (octomap::OcTree*) _map_ground;
            octomap::OcTree *tree = (octomap::OcTree*)_map;
            // octomap::OcTree *tree = dynamic_cast<octomap::OcTree*>(_map_ground);
            octomap::point3d source = octomap::point3d(0.f,0.f,0.f);
            octomap::point3d goal = (octomap::point3d) *_goal_ptr;
            octomap::point3d reached_goal;

            bool source_found = octo::get_nearest_neighbor(tree, source, octomap::point3d(2., 2., 3.)); 
            bool goal_found = octo::get_nearest_neighbor(tree, goal, octomap::point3d(.5, .5, 2.));

            std::cerr << "[getAStarPathToGoal] source_found=" << source_found << ", point=" << source.x() << ", " << source.y() << ", " << source.z() << std::endl;
            std::cerr << "[getAStarPathToGoal] goal_found=" << source_found << ", point=" << goal.x() << ", " << goal.y() << ", " << goal.z() << std::endl;

            if(source_found && goal_found){ // if exists projected points into the tree

                std::cout<<"OK2.."<<std::endl;

                octo::search_astar(tree, source, goal, reached_goal, came_from, cost_so_far);

                std::cout<<"OK3.."<<std::endl;

                if (reached_goal == goal)
                    path_temp = octo::reconstruct_astar(came_from, source, goal);
                else
                    path_temp = octo::reconstruct_astar(came_from, source, reached_goal);
                
                for (const auto point : path_temp)
                    path.push_back(Pose4DoF(point));

                std::cout<<"OK4.."<<std::endl;
                    
            } // else return empty vector

        }

        return path;

    }
}

