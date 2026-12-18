#include "tuw_mouse_teleop/mouse_teleop_node.hpp"

#include <chrono>
#include <memory>
#include <algorithm>
#include <opencv2/highgui.hpp>
#include <rclcpp_components/register_node_macro.hpp>

using namespace tuw_mouse_teleop;

namespace
{
constexpr int kSliderSteps = 100;  ///< slider positions 0 ... 100 map to 0.0 ... 1.0

int to_slider(double value) {return static_cast<int>(std::clamp(value, 0.0, 1.0) * kSliderSteps + 0.5);}
double from_slider(int pos) {return static_cast<double>(pos) / kSliderSteps;}
}  // namespace

MouseTeleopNode::MouseTeleopNode(const rclcpp::NodeOptions & options)
: Node("mouse_teleop", options)
{
  frame_id_ = this->declare_parameter<std::string>("frame_id", "base_link");
  linear_x_ = this->declare_parameter<double>("linear_x", 0.1);    // [m/s]
  angular_z_ = this->declare_parameter<double>("angular_z", 0.0);  // [rad/s]
  double rate = this->declare_parameter<double>("rate", 10.0);     // [Hz]
  window_size_ = this->declare_parameter<int>("window_size", 300);  // [pixel]

  pub_cmd_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
  timer_ = this->create_wall_timer(
    std::chrono::duration<double>(1.0 / rate), std::bind(&MouseTeleopNode::on_timer, this));

  RCLCPP_INFO(this->get_logger(), "publishing TwistStamped on %s with %.1f Hz", pub_cmd_->get_topic_name(), rate);
}

void MouseTeleopNode::on_timer()
{
  const std::string window = this->get_name();

  // simple window without toolbar and statusbar, with two sliders for the speeds
  if (canvas_.empty()) {
    canvas_ = cv::Mat(window_size_, window_size_, CV_8UC3, cv::Scalar(255, 255, 255));
    cv::namedWindow(window, cv::WINDOW_AUTOSIZE | cv::WINDOW_GUI_NORMAL);
    cv::createTrackbar("linear_x", window, nullptr, kSliderSteps);
    cv::createTrackbar("angular_z", window, nullptr, kSliderSteps);
    cv::setTrackbarPos("linear_x", window, to_slider(linear_x_));
    cv::setTrackbarPos("angular_z", window, to_slider(angular_z_));
  }
  cv::imshow(window, canvas_);
  cv::waitKey(1);  // lets OpenCV process the window events

  // speeds from the sliders: 0.0 ... 1.0
  linear_x_ = from_slider(cv::getTrackbarPos("linear_x", window));
  angular_z_ = from_slider(cv::getTrackbarPos("angular_z", window));

  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = frame_id_;
  msg.twist.linear.x = linear_x_;
  msg.twist.angular.z = angular_z_;
  pub_cmd_->publish(msg);
}

RCLCPP_COMPONENTS_REGISTER_NODE(tuw_mouse_teleop::MouseTeleopNode)
