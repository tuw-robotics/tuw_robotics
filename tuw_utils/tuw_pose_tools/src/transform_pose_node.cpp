#include "tuw_pose_tools/transform_pose.hpp"
#include <chrono>
#include <cmath>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace std::chrono_literals;

using namespace tuw_pose_tools;

TransformPoseNode::TransformPoseNode(const rclcpp::NodeOptions& options) : Node("tf2pose", options) {
    this->declare_parameter<std::string>("source_frame", "base_link");
    this->get_parameter("source_frame", source_frame_);
    this->declare_parameter<std::string>("input_frame", "wall");
    this->get_parameter("input_frame", input_frame_);
    this->declare_parameter<std::string>("target_frame", "map");
    this->get_parameter("target_frame", target_frame_);
    this->declare_parameter<bool>("debug", false);
    this->get_parameter("debug", debug_);
    

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "input", 10, std::bind(&TransformPoseNode::callback_pose, this, std::placeholders::_1));
    pub_transformed_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("output", 10);

    RCLCPP_INFO(this->get_logger(), "node ready");
    RCLCPP_INFO_ONCE(this->get_logger(),
                     "Computing transform \"%s\" to \"%s\" (pose of \"%s\" in \"%s\") using \"%s\" from the input topic",
                     source_frame_.c_str(), target_frame_.c_str(),
                     target_frame_.c_str(), source_frame_.c_str(), input_frame_.c_str());
    RCLCPP_INFO_ONCE(this->get_logger(),
                     "Required TFs: \"%s\" -> <input msg header.frame_id> and \"%s\" -> \"%s\"",
                     source_frame_.c_str(), target_frame_.c_str(), input_frame_.c_str());
}

void TransformPoseNode::callback_pose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
    const std::string& msg_frame = msg->header.frame_id;
    const auto timeout = rclcpp::Duration::from_seconds(0.1);

    RCLCPP_INFO_ONCE(this->get_logger(),
                     "Received pose in frame \"%s\": position [%.3f, %.3f, %.3f], orientation [%.3f, %.3f, %.3f, %.3f]",
                     msg_frame.c_str(),
                     msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
                     msg->pose.orientation.x, msg->pose.orientation.y,
                     msg->pose.orientation.z, msg->pose.orientation.w);

    if (!tf_buffer_->canTransform(msg_frame, source_frame_, msg->header.stamp, timeout)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "No TF from \"%s\" to \"%s\"", source_frame_.c_str(), msg_frame.c_str());
        return;
    }
    if (!tf_buffer_->canTransform(target_frame_, input_frame_, msg->header.stamp, timeout)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "No TF from \"%s\" to \"%s\"", input_frame_.c_str(), target_frame_.c_str());
        return;
    }

    // T_a_b: pose of frame b expressed in frame a
    geometry_msgs::msg::TransformStamped T_msg_source_msg;
    geometry_msgs::msg::TransformStamped T_target_input_msg;
    try {
        T_msg_source_msg = tf_buffer_->lookupTransform(msg_frame, source_frame_, msg->header.stamp);
        T_target_input_msg = tf_buffer_->lookupTransform(target_frame_, input_frame_, msg->header.stamp);
    } catch (const tf2::TransformException& ex) {
        RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
        return;
    }

    tf2::Transform T_msg_input;    // received msg: input_frame in msg_frame
    tf2::Transform T_msg_source;   // TF: source_frame in msg_frame
    tf2::Transform T_target_input; // TF: input_frame in target_frame
    tf2::fromMsg(msg->pose, T_msg_input);
    tf2::fromMsg(T_msg_source_msg.transform, T_msg_source);
    tf2::fromMsg(T_target_input_msg.transform, T_target_input);

    // How the new pose is computed (a --[T_a_b]--> b : pose of b expressed in a):
    //
    //   source_frame (base_link)
    //        ^
    //        | T_msg_source      TF lookup
    //        |
    //   msg_frame (camera_link, from msg->header.frame_id)
    //        |
    //        | T_msg_input       received msg->pose
    //        v
    //   input_frame (board)
    //        ^
    //        | T_target_input    TF lookup
    //        |
    //   target_frame (map)
    //
    //   source_frame (base_link) <--[T_msg_source]-- msg_frame (camera_link)
    //   msg_frame (camera_link) --[msg->pose]--> input_frame (board) <--[T_target_input]-- target_frame (map)
    //
    // result (published on "output"):
    //   source_frame (base_link) --[T_source_target]--> target_frame (map)
    //   T_target_source = T_target_input * T_msg_input^-1 * T_msg_source
    //   T_source_target = T_target_source^-1
    //
    // source_frame in target_frame
    tf2::Transform T_target_source = T_target_input * T_msg_input.inverse() * T_msg_source;
    // target_frame in source_frame (published)
    tf2::Transform T_source_target = T_target_source.inverse();

    geometry_msgs::msg::PoseStamped out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = source_frame_;
    tf2::toMsg(T_source_target, out.pose);
    pub_transformed_->publish(out);
}
