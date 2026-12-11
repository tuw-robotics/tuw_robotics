#ifndef TUW_SELFLOC__EKF2D_NODE_HPP_
#define TUW_SELFLOC__EKF2D_NODE_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "marker_msgs/msg/marker_detection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tuw_selfloc/ekf2d.hpp"
#include "tuw_selfloc/markers_hdl.hpp"

namespace tuw_selfloc
{
/**
 * Self-localization with an EKF in 2D using known markers.
 *
 * subscribes: marker      (marker_msgs/MarkerDetection) detections, drive the filter (prediction + correction)
 *             initialpose (geometry_msgs/PoseWithCovarianceStamped) resets the filter (e.g. rviz "2D Pose Estimate")
 * publishes:  pose        (geometry_msgs/PoseStamped) estimated pose of base_frame in map_frame
 *             tf          map_frame -> odom_frame
 * requires:   tf          odom_frame -> base_frame (odometry) and base_frame -> marker sensor frame
 */
class EKF2DNode : public rclcpp::Node
{
public:
  explicit EKF2DNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~EKF2DNode() override;

private:

  void declare_parameters();
  void read_noise_parameters();
  rcl_interfaces::msg::SetParametersResult callback_validate_parameters(const std::vector<rclcpp::Parameter> & parameters);
  void callback_post_set_parameters(const std::vector<rclcpp::Parameter> & parameters);

  // Callback for marker detections: prediction with odometry, correction with known markers
  void callback_marker(const marker_msgs::msg::MarkerDetection::SharedPtr msg);
  // Callback to (re)initialize the filter
  void callback_initialpose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  // Timer to publish the map -> odom tf
  void callback_tf_timer();

  // prediction with the odometry increment up to stamp, false if the odometry is not available
  bool predict(const rclcpp::Time & stamp, tf2::Transform & odom_to_base);
  // stops EKF2DPlot::draw() (if used) and joins thread_plotting_
  void stop_plotting();
  // publishes the pose and updates the map -> odom transform
  void publish(const rclcpp::Time & stamp, const tf2::Transform & odom_to_base);

  // ROS interfaces
  rclcpp::Subscription<marker_msgs::msg::MarkerDetection>::SharedPtr sub_marker_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_initialpose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::TimerBase::SharedPtr timer_tf_;
  OnSetParametersCallbackHandle::SharedPtr on_set_parameters_handle_;
  PostSetParametersCallbackHandle::SharedPtr post_set_parameters_handle_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Parameters (startup only)
  std::string known_markers_;  // path to the yaml file with the known marker poses
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  double transform_tolerance_;  // [s] future dating of the map -> odom tf
  double initial_sigma_xy_;     // [m] initial uncertainty, also used for the recovery
  double initial_sigma_yaw_;    // [rad]
  bool plot_;                   // true: the filter is an EKF2DPlot and the plotting thread runs

  // Parameters (changeable while running)
  EKF2D::MotionNoise motion_noise_;
  EKF2D::MeasurementNoise measurement_noise_;
  int recovery_frames_ = 0;

  // known (landmark) markers, loaded from known_markers_
  MarkersHdl markers_hdl_;

  // filter state, guarded by mutex_
  std::mutex mutex_;
  std::shared_ptr<EKF2D> ekf_;  // created in the constructor
  bool odom_initialized_ = false;     // true once a first odometry pose was received
  tf2::Transform odom_to_base_last_;  // odometry pose at the last filter step
  rclcpp::Time stamp_last_;           // time of the last filter step
  int rejected_frames_ = 0;           // frames in a row with all known markers rejected
  bool map_to_odom_valid_ = false;
  tf2::Transform map_to_odom_;        // correction published as tf

  // plotting thread, runs ekf_->draw(), started in the constructor and joined in the destructor
  std::thread thread_plotting_;
};

}  // namespace tuw_selfloc
#endif  // TUW_SELFLOC__EKF2D_NODE_HPP_
