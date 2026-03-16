/**
 * odom_bridge_node.cpp
 */

#include <ros/ros.h>
#include <ros/subscriber.h>
#include <tf2_ros/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>


class OdomNodeManager {
    public:
    static OdomNodeManager& get_instance() {
        static OdomNodeManager instance;
        return instance;
    }

    inline ros::NodeHandle& nh() {return _nh;}
    inline ros::Publisher& odom_pub() {return _odom_out_pub;}
    inline tf2_ros::TransformBroadcaster& br() {return _br;}
    inline std::string& frame_id() {return _frame_id;}
    inline std::string& odom_frame_id() {return _odom_frame_id;}
    inline bool& publish_tf() {return _publish_tf;}

    private:
    OdomNodeManager(): _nh("~") {}

    ros::NodeHandle _nh;
    ros::Publisher _odom_out_pub;
    tf2_ros::TransformBroadcaster _br;
    std::string _odom_frame_id;
    std::string _frame_id;
    
    bool _publish_tf;

    public:
    OdomNodeManager(OdomNodeManager const&) = delete;
    void operator=(OdomNodeManager const&) = delete;
};

void odom_in_cb(const nav_msgs::OdometryConstPtr &msg) {

    OdomNodeManager &node_manager = OdomNodeManager::get_instance();
    // Create a new odometry message to send and copy data
    nav_msgs::Odometry out_msg;
    out_msg.header = msg->header;
    out_msg.header.stamp = ros::Time::now();
    out_msg.header.frame_id = node_manager.odom_frame_id();
    out_msg.child_frame_id = node_manager.frame_id();
    out_msg.pose = msg->pose;
    out_msg.twist = msg->twist;
    // Send packet
    node_manager.odom_pub().publish(out_msg);
    // if publish_tf is true, then publish a tf transform between odom_frame_id and frame_id    
    if (node_manager.publish_tf()) {
        tf2_ros::TransformBroadcaster &br = node_manager.br();
        geometry_msgs::TransformStamped tf_msg;
        tf_msg.header = out_msg.header;
        tf_msg.child_frame_id = out_msg.child_frame_id;
        tf_msg.transform.translation.x = out_msg.pose.pose.position.x;
        tf_msg.transform.translation.y = out_msg.pose.pose.position.y;
        tf_msg.transform.translation.z = out_msg.pose.pose.position.z;
        
        tf_msg.transform.rotation.x = out_msg.pose.pose.orientation.x;
        tf_msg.transform.rotation.y = out_msg.pose.pose.orientation.y;
        tf_msg.transform.rotation.z = out_msg.pose.pose.orientation.z;
        tf_msg.transform.rotation.w = out_msg.pose.pose.orientation.w;

        br.sendTransform(tf_msg);
    }
}

int main(int argc, char* argv[]) {
    ros::init(argc, argv, "odom_bridge_node");
    OdomNodeManager &node_manager = OdomNodeManager::get_instance();
    ROS_INFO("MavSLAM Odom Bridge started.");

    ros::NodeHandle &nh = node_manager.nh();

    nh.param<std::string>("frame_id", node_manager.frame_id(), "firefly/base_link");
    nh.param<std::string>("odom_frame_id", node_manager.odom_frame_id(), "odom");
    nh.param("publish_tf", node_manager.publish_tf(), true);
    // TODO add params if needed ?

    ros::Subscriber sub_odom = nh.subscribe("/odom_in", 10, &odom_in_cb);
    node_manager.odom_pub() = nh.advertise<nav_msgs::Odometry>("/odom_out", 10);

    ros::spin();

    return 0;
}