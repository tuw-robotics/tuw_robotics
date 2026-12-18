#ifndef TUW_MOUSE__MOUSE_TELEOP_NODE_HPP_
#define TUW_MOUSE__MOUSE_TELEOP_NODE_HPP_

#include <chrono>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>

namespace tuw_mouse
{

/**
 * Publishes a geometry_msgs/TwistStamped on cmd_vel with a fixed rate while the left mouse button is pressed
 * or continuously after a right click until a right or middle click or the timeout,
 * a middle click starts the continuous publishing again with the last values
 * and shows a simple OpenCV window which reacts on mouse events.
 */
class MouseTeleopNode : public rclcpp::Node
{
public:
  explicit MouseTeleopNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_timer();
  /// OpenCV mouse callback, forwards the event to on_mouse
  static void on_mouse_callback(int event, int x, int y, int flags, void * userdata);
  /// called on mouse events in the window, x and y are pixel coordinates
  void on_mouse(int event, int x, int y, int flags);
  /// draws the coordinate axes into background_: v upwards, w to the left, zero in the center
  void draw_axes();
  /// v and w based on a pixel position in the window, the markings at 10% from the border are max_v and max_w,
  /// the values are limited to the max values and rounded to res_v and res_w
  void pixel_to_vw(const cv::Point & p, double & v, double & w) const;
  /// pixel position in the window of the values v and w
  cv::Point vw_to_pixel(double v, double w) const;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_cmd_vel_stamped_;  ///< used if use_stamped_velocity is true
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;                 ///< used if use_stamped_velocity is false
  bool use_stamped_velocity_;  ///< On true it uses TwistStamped messages, otherwise Twist
  geometry_msgs::msg::TwistStamped msg_;  ///< message to publish, v and w are set by a left click
  rclcpp::TimerBase::SharedPtr timer_;
  std::string frame_id_;
  std::string window_name_;  ///< window title: teleop, with the namespace first if one is used
  double max_v_;       ///< max linear velocity [m/s]
  double max_w_;       ///< max angular velocity [rad/s]
  double res_v_;       ///< resolution of the linear velocity [m/s]
  double res_w_;       ///< resolution of the angular velocity [rad/s]
  int window_size_;    ///< width and height of the window [pixel]
  cv::Mat background_; ///< coordinate axes, drawn once
  cv::Mat canvas_;     ///< image shown in the window: background_ with the current values
  cv::Point mouse_;    ///< last mouse position in the window [pixel]
  bool has_clicked_{false};  ///< true after the first left click
  bool left_pressed_{false}; ///< true while the left mouse button is pressed, messages are published then
  bool continuous_{false};   ///< true after a right click, messages are published until a right or middle click or the timeout
  double timeout_;           ///< continuous publishing stops after this time [s], <= 0 means no timeout
  std::chrono::steady_clock::time_point continuous_start_;  ///< time of the right click which started continuous publishing
};

}  // namespace tuw_mouse

#endif  // TUW_MOUSE__MOUSE_TELEOP_NODE_HPP_
