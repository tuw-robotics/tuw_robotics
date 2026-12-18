#ifndef TUW_MOUSE_TELEOP__MOUSE_TELEOP_NODE_HPP_
#define TUW_MOUSE_TELEOP__MOUSE_TELEOP_NODE_HPP_

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

namespace tuw_mouse_teleop
{

/**
 * Publishes a geometry_msgs/TwistStamped on cmd_vel with a fixed rate.
 * linear_x and angular_z are set with two sliders (0.0 ... 1.0) in an OpenCV window.
 */
class MouseTeleopNode : public rclcpp::Node
{
public:
  explicit MouseTeleopNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_timer();

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::string frame_id_;
  double linear_x_;
  double angular_z_;
  int window_size_;    ///< width and height of the window [pixel]
  cv::Mat canvas_;     ///< image shown in the window
};

}  // namespace tuw_mouse_teleop

#endif  // TUW_MOUSE_TELEOP__MOUSE_TELEOP_NODE_HPP_
