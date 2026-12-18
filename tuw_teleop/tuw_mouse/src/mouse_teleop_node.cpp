#include "tuw_mouse/mouse_teleop_node.hpp"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp_components/register_node_macro.hpp>

using namespace tuw_mouse;

MouseTeleopNode::MouseTeleopNode(const rclcpp::NodeOptions & options)
: Node("mouse_teleop", options)
{
  frame_id_ = this->declare_parameter<std::string>("frame_id", "base_link");
  msg_.header.frame_id = frame_id_;
  max_v_ = this->declare_parameter<double>("max_v", 1.0);           // [m/s]
  max_w_ = this->declare_parameter<double>("max_w", 1.0);           // [rad/s]
  res_v_ = this->declare_parameter<double>("res_v", 0.05);          // [m/s]
  res_w_ = this->declare_parameter<double>("res_w", 0.05);          // [rad/s]
  use_stamped_velocity_ = this->declare_parameter<bool>("use_stamped_velocity", true);
  timeout_ = this->declare_parameter<double>("timeout", 2.0);       // [s]
  double rate = this->declare_parameter<double>("rate", 10.0);      // [Hz]
  window_size_ = this->declare_parameter<int>("window_size", 300);  // [pixel]

  const std::string ns = this->get_namespace();
  window_name_ = (ns == "/") ? "teleop" : ns + "/teleop";

  if (use_stamped_velocity_) {
    pub_cmd_vel_stamped_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
  } else {
    pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  }
  timer_ = this->create_wall_timer(
    std::chrono::duration<double>(1.0 / rate), std::bind(&MouseTeleopNode::on_timer, this));

  RCLCPP_INFO(
    this->get_logger(), "publishing %s on %s with %.1f Hz while the left mouse button is pressed",
    use_stamped_velocity_ ? "TwistStamped" : "Twist",
    use_stamped_velocity_ ? pub_cmd_vel_stamped_->get_topic_name() : pub_cmd_vel_->get_topic_name(), rate);
}

void MouseTeleopNode::on_timer()
{
  const std::string & window = window_name_;

  // simple window without toolbar and statusbar
  if (background_.empty()) {
    background_ = cv::Mat(window_size_, window_size_, CV_8UC3, cv::Scalar(255, 255, 255));
    draw_axes();
    mouse_ = cv::Point(window_size_ / 2, window_size_ / 2);  // zero until the mouse moves over the window
    cv::namedWindow(window, cv::WINDOW_AUTOSIZE | cv::WINDOW_GUI_NORMAL);
    cv::setMouseCallback(window, &MouseTeleopNode::on_mouse_callback, this);
  }

  // values at the current mouse position in the top left corner, the space flag aligns positive and negative values
  background_.copyTo(canvas_);
  double v, w;
  pixel_to_vw(mouse_, v, w);
  char text[64];
  std::snprintf(text, sizeof(text), "[% .2f, % .2f]", v, w);
  cv::putText(canvas_, text, cv::Point(5, 15), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 0), 1, cv::LINE_AA);
  // bottom right in green: values of the last left click stored in msg_, nan until the first click
  if (has_clicked_) {
    v = msg_.twist.linear.x;
    w = msg_.twist.angular.z;
    // X at the values of the last click (limited and rounded): orange with a circle if published continuously, otherwise red
    const cv::Point marker = vw_to_pixel(v, w);
    if (continuous_) {
      cv::drawMarker(canvas_, marker, cv::Scalar(0, 165, 255), cv::MARKER_TILTED_CROSS, 10, 2, cv::LINE_AA);
      cv::circle(canvas_, marker, 9, cv::Scalar(0, 165, 255), 2, cv::LINE_AA);
    } else {
      cv::drawMarker(canvas_, marker, cv::Scalar(0, 0, 255), cv::MARKER_TILTED_CROSS, 10, 2, cv::LINE_AA);
    }
  } else {
    v = w = std::numeric_limits<double>::quiet_NaN();
  }
  std::snprintf(text, sizeof(text), "published: [% .2f, % .2f]", v, w);
  int baseline = 0;
  const cv::Size size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, 0.4, 1, &baseline);
  cv::putText(
    canvas_, text, cv::Point(canvas_.cols - size.width - 5, canvas_.rows - baseline - 5),
    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 160, 0), 1, cv::LINE_AA);
  cv::imshow(window, canvas_);
  cv::waitKey(1);  // lets OpenCV process the window events

  // the window close button ends the program
  if (cv::getWindowProperty(window, cv::WND_PROP_VISIBLE) < 1) {
    RCLCPP_INFO(this->get_logger(), "window closed, shutting down");
    timer_->cancel();
    rclcpp::shutdown();
    return;
  }

  // continuous publishing stops after the timeout
  if (continuous_ && timeout_ > 0.0 &&
    std::chrono::steady_clock::now() - continuous_start_ > std::chrono::duration<double>(timeout_))
  {
    continuous_ = false;
  }

  // publish while the left mouse button is pressed or continuously after a right click
  if (left_pressed_ || continuous_) {
    if (use_stamped_velocity_) {
      msg_.header.stamp = this->now();
      pub_cmd_vel_stamped_->publish(msg_);
    } else {
      pub_cmd_vel_->publish(msg_.twist);
    }
  }
}

void MouseTeleopNode::pixel_to_vw(const cv::Point & p, double & v, double & w) const
{
  const cv::Point center(background_.cols / 2, background_.rows / 2);
  const double d = background_.cols / 2.0 - 0.1 * background_.cols;  // pixel distance of the max markings
  v = std::clamp((center.y - p.y) / d * max_v_, -max_v_, max_v_);  // upwards positive
  w = std::clamp((center.x - p.x) / d * max_w_, -max_w_, max_w_);  // to the left positive

  // round to the resolution, limit again in case max is no multiple of the resolution, + 0.0 avoids -0.00
  if (res_v_ > 0.0) {v = std::clamp(std::round(v / res_v_) * res_v_, -max_v_, max_v_) + 0.0;}
  if (res_w_ > 0.0) {w = std::clamp(std::round(w / res_w_) * res_w_, -max_w_, max_w_) + 0.0;}
}

cv::Point MouseTeleopNode::vw_to_pixel(double v, double w) const
{
  const cv::Point2d center(background_.cols / 2, background_.rows / 2);
  const double d = background_.cols / 2.0 - 0.1 * background_.cols;  // pixel distance of the max markings
  return cv::Point(
    static_cast<int>(std::round(center.x - w / max_w_ * d)),
    static_cast<int>(std::round(center.y - v / max_v_ * d)));
}

void MouseTeleopNode::draw_axes()
{
  const cv::Point center(background_.cols / 2, background_.rows / 2);
  const cv::Scalar color(0, 0, 0);
  // markings 10% of the window size away from the border: +v = max_v and +w = max_w
  const int d = static_cast<int>(background_.cols / 2.0 - 0.1 * background_.cols);

  // v: upwards, w: to the left, both from the -max to the +max marking
  cv::line(background_, center + cv::Point(0, d), center - cv::Point(0, d), color, 1, cv::LINE_AA);
  cv::line(background_, center + cv::Point(d, 0), center - cv::Point(d, 0), color, 1, cv::LINE_AA);
  const int t = 4;  // half tick length [pixel]
  for (int sign : {-1, 1}) {
    for (int dm : {d, d / 2}) {  // max and half max values
      cv::line(background_, center + cv::Point(-t, sign * dm), center + cv::Point(t, sign * dm), color, 1, cv::LINE_AA);
      cv::line(background_, center + cv::Point(sign * dm, -t), center + cv::Point(sign * dm, t), color, 1, cv::LINE_AA);
    }
  }
  char text[32];
  std::snprintf(text, sizeof(text), "%.2f m/s", max_v_);
  cv::putText(background_, text, center + cv::Point(t + 4, -d + 4), cv::FONT_HERSHEY_SIMPLEX, 0.35, color, 1, cv::LINE_AA);
  std::snprintf(text, sizeof(text), "%.2f rad/s", max_w_);
  cv::putText(background_, text, center + cv::Point(-d - 10, t + 14), cv::FONT_HERSHEY_SIMPLEX, 0.35, color, 1, cv::LINE_AA);
  // axis names on the other side of the markings, opposite to the values
  cv::putText(background_, "v", center + cv::Point(-t - 14, -d + 5), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
  cv::putText(background_, "w", center + cv::Point(-d - 5, -t - 6), cv::FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv::LINE_AA);
}

void MouseTeleopNode::on_mouse_callback(int event, int x, int y, int flags, void * userdata)
{
  static_cast<MouseTeleopNode *>(userdata)->on_mouse(event, x, y, flags);
}

void MouseTeleopNode::on_mouse(int event, int x, int y, int flags)
{
  mouse_ = cv::Point(x, y);  // called on every mouse move over the window
  auto set_msg_from_mouse = [this]() {  // v and w at the mouse position into msg_
      double v, w;
      pixel_to_vw(mouse_, v, w);
      msg_.twist.linear.x = v;
      msg_.twist.angular.z = w;
      has_clicked_ = true;
    };
  if (event == cv::EVENT_LBUTTONDOWN) {
    left_pressed_ = true;
    continuous_ = false;  // the left button takes over
  } else if (event == cv::EVENT_RBUTTONDOWN) {
    continuous_ = !continuous_;  // a right click starts continuous publishing, a second one stops it
    if (continuous_) {
      set_msg_from_mouse();
      continuous_start_ = std::chrono::steady_clock::now();
    }
  } else if (event == cv::EVENT_MBUTTONDOWN) {
    // a middle click stops continuous publishing or starts it again with the last values for the timeout period
    if (continuous_) {
      continuous_ = false;
    } else if (has_clicked_) {
      continuous_ = true;
      continuous_start_ = std::chrono::steady_clock::now();
    }
  } else if (event == cv::EVENT_LBUTTONUP) {
    left_pressed_ = false;
  } else if (event == cv::EVENT_MOUSEMOVE && !(flags & cv::EVENT_FLAG_LBUTTON)) {
    left_pressed_ = false;  // in case the button up event was missed
  }
  // on a left click and while the left button is pressed: v and w to publish
  if (left_pressed_) {
    set_msg_from_mouse();
  }
}

RCLCPP_COMPONENTS_REGISTER_NODE(tuw_mouse::MouseTeleopNode)
