#include "tuw_pose_tools/map2odom_node.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace tuw_pose_tools;

Map2OdomNode::Map2OdomNode(const rclcpp::NodeOptions& options) : Node("map2odom", options) {
    rcl_interfaces::msg::ParameterDescriptor pose_target_frame_desc;
    pose_target_frame_desc.description = "Target frame of the pose (e.g. map)";
    this->declare_parameter<std::string>("pose_target_frame", "map", pose_target_frame_desc);
    this->get_parameter("pose_target_frame", pose_target_frame_);
    rcl_interfaces::msg::ParameterDescriptor tf_child_frame_desc;
    tf_child_frame_desc.description = "Child frame of the published transform (e.g. odom)";
    this->declare_parameter<std::string>("tf_child_frame", "odom", tf_child_frame_desc);
    this->get_parameter("tf_child_frame", tf_child_frame_);

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "pose", 10, std::bind(&Map2OdomNode::callback_pose, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "node ready");
}

void Map2OdomNode::callback_pose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
    // the incoming pose is the pose of the map origin (pose_target_frame) relative to msg->header.frame_id (e.g. base_link)
    std::string pose_source_frame = msg->header.frame_id;

    // T_base_odom: pose of odom (tf_child_frame) relative to base_link (pose_source_frame) from tf
    geometry_msgs::msg::TransformStamped tf_base_odom_msg;
    try {
        RCLCPP_INFO_ONCE(this->get_logger(), "Requesting transform %s -> %s",
                         pose_source_frame.c_str(), tf_child_frame_.c_str());
        tf_base_odom_msg = tf_buffer_->lookupTransform(pose_source_frame, tf_child_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
        RCLCPP_INFO(this->get_logger(), "Could not transform %s to %s: %s",
                    pose_source_frame.c_str(), tf_child_frame_.c_str(), ex.what());
        return;
    }

    geometry_msgs::msg::TransformStamped tf_map_odom;
    tf_map_odom.header.stamp = msg->header.stamp;
    tf_map_odom.header.frame_id = pose_target_frame_;
    tf_map_odom.child_frame_id = tf_child_frame_;

    // T_map_odom = T_map_base * T_base_odom = T_base_map^-1 * T_base_odom
    tf2::Transform tf_base_map, tf_base_odom;
    tf2::fromMsg(msg->pose, tf_base_map);
    tf2::fromMsg(tf_base_odom_msg.transform, tf_base_odom);
    tf2::toMsg(tf_base_map.inverse() * tf_base_odom, tf_map_odom.transform);

    tf_broadcaster_->sendTransform(tf_map_odom);
}
