#ifndef TUW_POSE_TOOLS__MAP2ODOM_NODE_HPP_
#define TUW_POSE_TOOLS__MAP2ODOM_NODE_HPP_

#include <string>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace tuw_pose_tools {
class Map2OdomNode : public rclcpp::Node {
  public:
    explicit Map2OdomNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  private:

    // Callback for pose subscription
    void callback_pose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);

    // ROS interfaces for topic subscription
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;

    // broadcaster for the map -> odom transform
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // buffer and listener to look up transforms from tf
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    // Parameters
    std::string pose_target_frame_; // e.g., "map"
    std::string tf_child_frame_;    // e.g., "odom"
};

} // namespace tuw_pose_tools
RCLCPP_COMPONENTS_REGISTER_NODE(tuw_pose_tools::Map2OdomNode)
#endif // TUW_POSE_TOOLS__MAP2ODOM_NODE_HPP_
