#ifndef TUW_POSE_TOOLS__TRANSFORM_POSE_HPP_
#define TUW_POSE_TOOLS__TRANSFORM_POSE_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace tuw_pose_tools {
class TransformPoseNode : public rclcpp::Node {
  public:
    explicit TransformPoseNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  private:

    // Callback for pose subscription
    void callback_pose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);

    // ROS interfaces for topic subscription
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_transformed_;

    // ROS interfaces
    rclcpp::TimerBase::SharedPtr timer_;

    // Parameters
    std::string source_frame_;
    std::string input_frame_;
    std::string target_frame_;
    bool debug_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

} // namespace tuw_pose_tools
RCLCPP_COMPONENTS_REGISTER_NODE(tuw_pose_tools::TransformPoseNode)
#endif // TUW_POSE_TOOLS__TRANSFORM_POSE_HPP_
