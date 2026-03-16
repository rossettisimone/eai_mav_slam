/**
 * planner_node.cpp
 */

#include <ros/ros.h>
#include <ros/subscriber.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/TransformStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/CameraInfo.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <dynamic_reconfigure/server.h>
#include <mavslam_planning/parameters_serverConfig.h>

#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <octomap/octomap.h>
#include <octomap_ros/conversions.h>

// PCL specific includes
#include <sensor_msgs/PointCloud2.h>

#include "trajectory_planner.hpp"
#include "viz.hpp"

namespace mavslam {

    using planner_cb_params = MavTrajectoryPlanner::planner_cb_params;


    class NodeManager {
        public:
        
        static NodeManager& get_instance() {
            static NodeManager instance;
            return instance;
        }

        inline ros::NodeHandle& nh() {return _nh;}
        inline ros::Publisher& control_pub() {return _control_pub;}
        inline ros::Publisher& viz_pub() {return _viz_pub;}
        inline ros::Publisher& viz_pub_a_star() {return _viz_pub_a_star;}
        inline MavTrajectoryPlanner& planner() {return _planner;}
        inline std::string& frame_id() {return _frame_id;}
        inline std::string& fixed_frame_id() {return _fixed_frame_id;}
        inline std::string& camera_frame_id() {return _camera_frame_id;}
        inline float& planner_freq() {return _planner_freq;}
        inline std::size_t& viz_id() {return _viz_msg_id;}

        private:
        NodeManager(): _nh("~"), _planner(), _planner_trajectory() {}

        ros::NodeHandle _nh;             // Node Handler for ROS
        ros::Publisher _control_pub;     // Control Messages Publisher
        ros::Publisher _viz_pub;         // Viz Marker Publisher
        ros::Publisher _viz_pub_a_star;  // Viz Marker Publisher
        MavTrajectoryPlanner _planner;   // Planner object
        std::string _frame_id;           // base_link id 
        std::string _fixed_frame_id;     // fixed_frame id
        std::string _camera_frame_id;    // camera_frame id
        float _planner_freq;             // Frequency of the planner in hz
        Trajectory4DoF _planner_trajectory;
        std::size_t _viz_msg_id = 0;     // Visualization message id (incremental)

        public:
        NodeManager(NodeManager const&) = delete;
        void operator=(NodeManager const&) = delete;
    };

    void goal_msg_cb(const geometry_msgs::PoseStampedConstPtr &msg) {
        Pose4DoF goal_pose = Pose4DoF(msg->pose.position, msg->pose.orientation);
        
        ROS_INFO("Received new goal: position=[x=%.3f, y=%.3f, z=%.3f], orientation=[x=%.3f, y=%.3f, z=%.3f, w=%.3f]",
            goal_pose.position.x(), goal_pose.position.y(), goal_pose.position.z(),
            goal_pose.orientation.x(), goal_pose.orientation.y(), goal_pose.orientation.z(), 
            goal_pose.orientation.w());
        
        MavTrajectoryPlanner &planner = NodeManager::get_instance().planner();
        planner.setGoal(goal_pose);
    }

    void octomap_msg_cb(const octomap_msgs::OctomapConstPtr &msg) {
        ROS_INFO("Received new octomap");
        octomap::AbstractOcTree *new_map = octomap_msgs::msgToMap(*msg);
        ROS_INFO("New Octomap has size: %lu\n", new_map->size());

        MavTrajectoryPlanner &planner = NodeManager::get_instance().planner();
        planner.setMap(new_map);
    }

    void cloud_msg_cb(const sensor_msgs::PointCloud2ConstPtr& msg){
        ROS_INFO("Received new pointcloud");
        // Create a container for the data.
        octomap::Pointcloud *cloud = new octomap::Pointcloud();
        octomap::pointCloud2ToOctomap(*msg, *cloud);
        octomap::OcTree *new_map = new octomap::OcTree(0.1);
        octomap::point3d origin = octomap::point3d(0.f,0.f,0.f);
        new_map->insertPointCloud(*cloud, origin);
        // Convert to PCL data type
        ROS_INFO("Converted to Octomap with size: %lu\n", new_map->size());

        MavTrajectoryPlanner &planner = NodeManager::get_instance().planner();
        planner.setGroundPCL(new_map);
    
    }

    template<typename T>
    std::vector<double> ros2std(T from_vector) {
        std::vector<double> to_vector;
        std::copy(from_vector.begin(), from_vector.end(),
                std::back_inserter(to_vector));
    
        return to_vector;
    }

    void camera_info_msg_cb(const sensor_msgs::CameraInfoConstPtr &msg) {
        ROS_INFO("Received camera info: width=%d, height=%d\n", msg->width, msg->height);
        MavTrajectoryPlanner::Camera cam;
        cam.height = msg->height;
        cam.width = msg->width;
        cam.distortion_model = msg->distortion_model;  
        cam.D = Eigen::Map<Eigen::Matrix<double,5,1>>(ros2std(msg->D).data());
        cam.K = Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(ros2std(msg->K).data());
        cam.R = Eigen::Map<Eigen::Matrix<double,3,3,Eigen::RowMajor>>(ros2std(msg->R).data());
        cam.P = Eigen::Map<Eigen::Matrix<double,3,4,Eigen::RowMajor>>(ros2std(msg->P).data());
        cam.binning_x = msg->binning_x;
        cam.binning_y = msg->binning_y;
        MavTrajectoryPlanner &planner = NodeManager::get_instance().planner();
        planner.setCamera(cam);
    }

    void planner_ReachingSubGoal_cb(const planner_cb_params &args) {
        ROS_INFO("Planner: ReachingSubGoal: [%.3f, %.3f, %.3f]",
            args.subgoal.position.x(),
            args.subgoal.position.y(),
            args.subgoal.position.z());
    }
    
    void planner_GoalReached_cb(const planner_cb_params &args) {
        ROS_INFO("Planner: GoalReached: [%.3f, %.3f, %.3f]",
            args.subgoal.position.x(),
            args.subgoal.position.y(),
            args.subgoal.position.z());
        ROS_INFO("Plotting ground path");
        NodeManager &nm = NodeManager::get_instance();
        std::size_t &msg_id = nm.viz_id();


        visualization_msgs::MarkerArray viz_msg;
        visualization_msgs::Marker path_msg = viz::samples2marker_nodes(args.path_goal, nm.fixed_frame_id(), "planner_safe_path", msg_id);
        path_msg.scale.x = .2;
        path_msg.scale.y = .2;
        path_msg.color.r = 1;
        path_msg.color.g = 0;
        path_msg.color.b = 0;
        
        viz_msg.markers.push_back(path_msg);
        nm.viz_pub().publish(viz_msg);
    }
    
    void planner_AtSubGoal_cb(const planner_cb_params &args) {
        ROS_INFO("Planner: AtSubGoal: [%.3f, %.3f, %.3f]",
            args.subgoal.position.x(),
            args.subgoal.position.y(),
            args.subgoal.position.z());

        NodeManager &nm = NodeManager::get_instance();
        static Pose4DoF prev_subgoal = nm.planner().pose();
        std::size_t &msg_id = nm.viz_id();

        // Send to Viz the samples
        visualization_msgs::MarkerArray viz_msg;
        viz_msg.markers.push_back(viz::samples2marker_nodes(args.new_samples, nm.fixed_frame_id(), "planner_nodes", msg_id)); // Sampled Nodes
        viz_msg.markers.push_back(viz::samples2marker_edges(args.new_samples, prev_subgoal, nm.fixed_frame_id(), "planner_edges", msg_id)); // Sampled Edges
        viz_msg.markers.push_back(viz::samples2marker_trajectory(prev_subgoal, args.subgoal, nm.fixed_frame_id(), "planner_trajectory", msg_id)); // Computed Trajectory

        prev_subgoal = args.subgoal;
        nm.viz_pub().publish(viz_msg);
    }

    void planner_Steady_cb(const planner_cb_params &args) {
        ROS_INFO("Planner: Steady: [%.3f, %.3f, %.3f]",
            args.subgoal.position.x(),
            args.subgoal.position.y(),
            args.subgoal.position.z());
    }

    void planner_OrientingSubGoal_cb(const planner_cb_params &args) {
        ROS_INFO("Planner: OrientingSubGoal: [%.3f, %.3f, %.3f]",
            args.subgoal.position.x(),
            args.subgoal.position.y(),
            args.subgoal.position.z());
    }

    void planner_AlignedSubGoal_cb(const planner_cb_params &args) {
        ROS_INFO("Planner: AlignedSubGoal: [%.3f, %.3f, %.3f]",
            args.subgoal.position.x(),
            args.subgoal.position.y(),
            args.subgoal.position.z());
    }

    void planner_set_subgoal_cb(const MavTrajectoryPlanner::PoseSample &sample) {
        ROS_INFO("New SubGoal: position=[x=%.3f, y=%.3f, z=%.3f], orientation=[x=%.3f, y=%.3f, z=%.3f, w=%.3f], weight=%f",
            sample.pose.position.x(),
            sample.pose.position.y(),
            sample.pose.position.z(),
            sample.pose.orientation.x(),
            sample.pose.orientation.y(),
            sample.pose.orientation.z(),
            sample.pose.orientation.w(),
            sample.weight);
        
        geometry_msgs::PoseStamped pose_msg;
        pose_msg.header.stamp = ros::Time::now();

        // TODO: Add PoseStamped <-> Pose4DoF operator
        pose_msg.pose.position.x = sample.pose.position.x();
        pose_msg.pose.position.y = sample.pose.position.y();
        pose_msg.pose.position.z = sample.pose.position.z();
        pose_msg.pose.orientation.x = sample.pose.orientation.x();
        pose_msg.pose.orientation.y = sample.pose.orientation.y();
        pose_msg.pose.orientation.z = sample.pose.orientation.z();
        pose_msg.pose.orientation.w = sample.pose.orientation.w();

        ros::Publisher &pub = NodeManager::get_instance().control_pub();
        pub.publish(pose_msg);
    }

    void dynamic_parameters_cb(mavslam_planning::parameters_serverConfig &config, unsigned long) {
        ROS_INFO("Dynamic Reconfigure request received.");
        NodeManager &nm = NodeManager::get_instance();
        MavTrajectoryPlanner::SamplingStrategy &sampling_strategy = nm.planner().strategy();
        MavTrajectoryPlanner::SamplingWeightStrategy &sampling_weights_strategy = nm.planner().weights();
        MavTrajectoryPlanner::PlannerParams &planner_params = nm.planner().params();
        MavTrajectoryPlanner::MAVSpecs &mav_specs = nm.planner().specs();

        sampling_strategy.max_range = config.max_range;
        sampling_strategy.min_range = config.min_range;
        sampling_strategy.max_height = config.max_height;
        sampling_strategy.min_height = config.min_height;
        sampling_strategy.no_samples = config.no_samples;
        sampling_strategy.no_frontiers = config.no_frontiers;
        sampling_strategy.occ_prob = config.occ_prob;
        sampling_strategy.exploration_rate = config.exploration_rate;
        sampling_weights_strategy.w_goal = config.w_goal;
        sampling_weights_strategy.w_goal_yaw = config.w_goal_yaw;
        sampling_weights_strategy.w_entropy = config.w_entropy;
        sampling_weights_strategy.w_unexplored = config.w_unexplored;
        planner_params.max_goal_err_pos = config.max_goal_error_pos;
        planner_params.max_goal_err_yaw = config.max_goal_error_yaw;
        mav_specs.safe_range = config.safe_range;
    }
    
    int main(int argc, char* argv[]) {
        ros::init(argc, argv, "planner_node");
        NodeManager &node_manager = NodeManager::get_instance();
        ROS_INFO("MavSLAM Planner node started.");

        MavTrajectoryPlanner::SamplingStrategy sampling_strategy;
        MavTrajectoryPlanner::SamplingWeightStrategy sampling_weight_strategy;
        MavTrajectoryPlanner::PlannerParams planner_params;
        MavTrajectoryPlanner::MAVSpecs mav_specs;

        ros::NodeHandle &nh = node_manager.nh();
        // Load parameters
        nh.param("max_range", sampling_strategy.max_range, 3.f);
        nh.param("min_range", sampling_strategy.min_range, 0.1f);
        nh.param("max_yaw", sampling_strategy.max_yaw, 0.f);
        nh.param("max_height", sampling_strategy.max_height, 3.f);
        nh.param("min_height", sampling_strategy.min_height, 1.f);
        nh.param("no_samples", sampling_strategy.no_samples, 40);
        nh.param("no_frontiers", sampling_strategy.no_frontiers, 10);
        nh.param("occ_prob", sampling_strategy.occ_prob, 0.7f);
        nh.param("exploration_rate", sampling_strategy.exploration_rate, 0.6f);
        nh.param("Optimizer/w_goal", sampling_weight_strategy.w_goal, 1.0f);
        nh.param("Optimizer/w_goal_yaw", sampling_weight_strategy.w_goal_yaw, 0.5f); 
        nh.param("Optimizer/w_entropy", sampling_weight_strategy.w_entropy, 1.0f);
        nh.param("Optimizer/w_unexplored", sampling_weight_strategy.w_unexplored, 0.5f);
        nh.param("Optimizer/max_goal_error_pos", planner_params.max_goal_err_pos, 0.3f);
        nh.param("Optimizer/max_goal_error_yaw", planner_params.max_goal_err_yaw, 0.01f);


        nh.param("safe_range", mav_specs.safe_range, 1.0f);


        nh.param("planner_freq", node_manager.planner_freq(), 10.f);
        nh.param<std::string>("frame_id", node_manager.frame_id(), "firefly/base_link");
        nh.param<std::string>("camera_frame_id", node_manager.camera_frame_id(), "firefly/vi_sensor/camera_depth_optical_center_link");
        nh.param<std::string>("fixed_frame_id", node_manager.fixed_frame_id(), "map");

        MavTrajectoryPlanner &planner = node_manager.planner();
        // Load parameters in MavTrajectoryPlanner
        planner.strategy() = sampling_strategy;
        planner.weights() = sampling_weight_strategy;
        planner.params() = planner_params;
        // Setup planner callbacks
        planner.subscribe_event(MavTrajectoryPlanner::PlannerState::Steady, &planner_Steady_cb);
        planner.subscribe_event(MavTrajectoryPlanner::PlannerState::ReachingSubGoal, &planner_ReachingSubGoal_cb);
        planner.subscribe_event(MavTrajectoryPlanner::PlannerState::GoalReached, &planner_GoalReached_cb);
        planner.subscribe_event(MavTrajectoryPlanner::PlannerState::AtSubGoal, &planner_AtSubGoal_cb);
        planner.subscribe_event(MavTrajectoryPlanner::PlannerState::OrientingSubGoal, &planner_OrientingSubGoal_cb);
        planner.subscribe_event(MavTrajectoryPlanner::PlannerState::AlignedSubGoal, &planner_AlignedSubGoal_cb);
        planner.subgoal_cb() = &planner_set_subgoal_cb;

        // Dynamic reconfigure
        dynamic_reconfigure::Server<mavslam_planning::parameters_serverConfig> server;
        dynamic_reconfigure::Server<mavslam_planning::parameters_serverConfig>::CallbackType f;
        f = boost::bind(&dynamic_parameters_cb, _1, _2);
        server.setCallback(f);
        
        // Subscribe to topics
        ros::Subscriber sub_goal = nh.subscribe("/goal", 1, &goal_msg_cb);
        ros::Subscriber sub_octo = nh.subscribe("/octomap_full", 10, &octomap_msg_cb);
        // ros::Subscriber sub_cloud = nh.subscribe("/octomap_ground", 1, &cloud_msg_cb);
        
        node_manager.control_pub() = nh.advertise<geometry_msgs::PoseStamped>("/command", 10);
        node_manager.viz_pub() = nh.advertise<visualization_msgs::MarkerArray>("/planner_visualization_marker", 10);
        node_manager.viz_pub_a_star() = nh.advertise<visualization_msgs::MarkerArray>("/planner_a_star", 10);
        
        sensor_msgs::CameraInfoConstPtr cam_msgs = ros::topic::waitForMessage<sensor_msgs::CameraInfo>("/firefly/vi_sensor/camera_depth/camera/camera_info", nh);

        if(cam_msgs != NULL){
            camera_info_msg_cb(cam_msgs);
        }        

        
        // Wait for map-base_link transform
        tf2_ros::Buffer tfBuffer;
        tf2_ros::TransformListener tfListener(tfBuffer);

        ROS_INFO("Waiting for [%s]->[%s] transform to become available.", 
                    node_manager.fixed_frame_id().c_str(),
                    node_manager.frame_id().c_str());
        
        ROS_INFO("Waiting for [%s]->[%s] transform to become available.", 
                    node_manager.camera_frame_id().c_str(),
                    node_manager.fixed_frame_id().c_str());
        
        
        geometry_msgs::TransformStamped robot_poseStamped;
        geometry_msgs::TransformStamped camera_poseStamped;

        ros::Rate r(node_manager.planner_freq());
        while (nh.ok()) {
            try {
                robot_poseStamped = tfBuffer.lookupTransform(node_manager.fixed_frame_id(), node_manager.frame_id(), ros::Time(0), ros::Duration(6));
                camera_poseStamped = tfBuffer.lookupTransform(node_manager.camera_frame_id(), node_manager.fixed_frame_id(), ros::Time(0), ros::Duration(6));
            } catch (tf2::TransformException &ex) {
                ROS_WARN("%s Retrying...", ex.what());
                continue;
            }           

            planner.pose() = Pose4DoF(robot_poseStamped.transform);
            planner.camera() = Pose4DoF(camera_poseStamped.transform);

            //ROS_INFO("mav_position=[%.3f, %.3f, %.3f]", 
            //    planner.pose().position.x(),
            //    planner.pose().position.y(),
            //    planner.pose().position.z());
            planner.spin();
            //ROS_INFO("%d", planner.state());
            
            ros::spinOnce();
            r.sleep();
        }        
        return 0;
    }   
}

int main(int argc, char *argv[]) {
    return mavslam::main(argc, argv);
}

