#ifndef TUW_SELFLOC_VIZ__VIZ_NODE_HPP_
#define TUW_SELFLOC_VIZ__VIZ_NODE_HPP_

#include <atomic>
#include <mutex>
#include <thread>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

class mglGraph;

namespace tuw_selfloc_viz
{
/**
 * Dummy visualization node.
 * Subscribes to the topic pose (geometry_msgs/PoseWithCovarianceStamped) and shows the last
 * received pose in a MathGL (FLTK) window as an arrow with its x, y uncertainty as 2 sigma ellipse.
 *
 * Threads:
 *   the window runs in its own thread, all FLTK calls stay in this thread
 *   callback_pose() copies the message for drawing
 */
class VizNode : public rclcpp::Node
{
public:
  explicit VizNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~VizNode() override;

  /// draws the scene, used by the window
  void draw_scene(mglGraph * gr);

private:
  static constexpr double kAreaMin = -2.0;    ///< [m] plotted area in x and y
  static constexpr double kAreaMax = 2.0;     ///< [m]
  static constexpr double kGridStep = 0.5;    ///< [m] distance between grid lines
  static constexpr double kArrowLength = 0.3; ///< [m] length of the pose arrow
  static constexpr double kEllipseSigma = 2.0;  ///< size of the uncertainty ellipse in standard deviations

  void callback_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);

  /// opens the window and redraws it after every new pose until running_ is false or the window is closed
  void draw();

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;

  std::mutex mutex_draw_;  ///< guards pose_
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose_;
  std::atomic<bool> running_{true};  ///< false: draw() returns
  std::atomic<bool> updated_{true};  ///< true: the window needs a redraw
  std::thread thread_draw_;
};

}  // namespace tuw_selfloc_viz
#endif  // TUW_SELFLOC_VIZ__VIZ_NODE_HPP_
