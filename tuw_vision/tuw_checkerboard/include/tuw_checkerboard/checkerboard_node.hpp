#ifndef TUW_CHECKERBOARD__CHECKERBOARD_NODE_HPP_
#define TUW_CHECKERBOARD__CHECKERBOARD_NODE_HPP_

#include <image_geometry/pinhole_camera_model.hpp>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <marker_msgs/msg/fiducial_detection.hpp>
#include <marker_msgs/msg/marker_detection.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "tuw_checkerboard/checkerboard_node_parameters.hpp"

namespace tuw_checkerboard
{

/**
 * Detects one checkerboard with OpenCV and estimates its pose relative to the camera (solvePnP).
 * Publishes the pose as tf, marker_msgs/MarkerDetection, marker_msgs/FiducialDetection and geometry_msgs/PoseStamped.
 */
class CheckerboardNode : public rclcpp::Node
{
public:
  explicit CheckerboardNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void callbackCamera(const sensor_msgs::msg::Image::ConstSharedPtr & image_msg, const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info_msg);
  void updateParameters();  ///< reads the current parameters and rebuilds the object corners
  void drawAxes();          ///< draws the checkerboard coordinate axes into image_rgb_

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<marker_msgs::msg::MarkerDetection>::SharedPtr pub_markers_;
  rclcpp::Publisher<marker_msgs::msg::FiducialDetection>::SharedPtr pub_fiducials_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  image_transport::CameraSubscriber sub_cam_;

  image_geometry::PinholeCameraModel cam_model_;
  cv::Mat image_grey_;
  cv::Mat image_rgb_;
  std::vector<cv::Point2f> image_corners_;
  std::vector<cv::Point3f> object_corners_;
  cv::Mat_<double> intrinsic_matrix_;
  cv::Mat_<double> extrinsic_matrix_;
  cv::Mat_<double> projection_matrix_;
};

}  // namespace tuw_checkerboard

#endif  // TUW_CHECKERBOARD__CHECKERBOARD_NODE_HPP_
