/**
 * @author Markus Bader <markus.bader@tuwien.ac.at>
 *
 * Copyright (c) 2026, Markus Bader / TU Wien
 * SPDX-License-Identifier: BSD-3-Clause
 * See the LICENSE file of this package.
 **/

#include "tuw_checkerboard/checkerboard_node.hpp"

#include <algorithm>
#include <cmath>
#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <string>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>

namespace tuw_checkerboard
{

CheckerboardNode::CheckerboardNode(const rclcpp::NodeOptions & options)
: Node("checkerboard", options)
{
  param_listener_ = std::make_shared<ParamListener>(get_node_parameters_interface());
  updateParameters();

  pub_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("pose", 1);
  pub_markers_ = create_publisher<marker_msgs::msg::MarkerDetection>("markers", 10);
  pub_fiducials_ = create_publisher<marker_msgs::msg::FiducialDetection>("fiducials", 10);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // subscribes to "image" and "camera_info" in the node namespace;
  // best effort (sensor data) QoS also connects to reliable camera publishers
  sub_cam_ = image_transport::create_camera_subscription(
    *this, "image",
    std::bind(&CheckerboardNode::callbackCamera, this, std::placeholders::_1, std::placeholders::_2),
    params_.image_transport, rclcpp::SensorDataQoS());

  RCLCPP_INFO(
    get_logger(), "Waiting for '%s' (%s) and its camera_info, checkerboard %ldx%ld, square size %.3f m",
    sub_cam_.getTopic().c_str(), params_.image_transport.c_str(), params_.checkerboard_columns, params_.checkerboard_rows,
    params_.checkerboard_square_size);
}

void CheckerboardNode::updateParameters()
{
  params_ = param_listener_->get_params();

  object_corners_.clear();
  for (int i = 0; i < params_.checkerboard_rows; i++) {
    for (int j = 0; j < params_.checkerboard_columns; j++) {
      object_corners_.push_back(cv::Point3f(float(i * params_.checkerboard_square_size), float(j * params_.checkerboard_square_size), 0.f));
    }
  }
}

/*
 * Camera callback
 * detects chessboard pattern using opencv and finds camera to image tf using solvePnP
 */
void CheckerboardNode::callbackCamera(const sensor_msgs::msg::Image::ConstSharedPtr & image_msg, const sensor_msgs::msg::CameraInfo::ConstSharedPtr & info_msg)
{
  if (param_listener_->is_old(params_)) {
    updateParameters();
  }

  cv::Size patternsize(params_.checkerboard_columns, params_.checkerboard_rows);
  try {
    cv_bridge::CvImagePtr input_bridge = cv_bridge::toCvCopy(image_msg, sensor_msgs::image_encodings::MONO8);
    if (params_.rotate_camera_image_180) {
      cv::flip(input_bridge->image, image_grey_, -1);
    } else {
      image_grey_ = input_bridge->image;
    }
    cv::cvtColor(image_grey_, image_rgb_, cv::COLOR_GRAY2BGR);
  } catch (cv_bridge::Exception & ex) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Failed to convert image: %s", ex.what());
    return;
  }

  int flags = 0;
  if (params_.adaptive_thresh) {flags += cv::CALIB_CB_ADAPTIVE_THRESH;}
  if (params_.normalize_image) {flags += cv::CALIB_CB_NORMALIZE_IMAGE;}
  if (params_.filter_quads) {flags += cv::CALIB_CB_FILTER_QUADS;}
  if (params_.fast_check) {flags += cv::CALIB_CB_FAST_CHECK;}
  bool patternfound = cv::findChessboardCorners(image_grey_, patternsize, image_corners_, flags);

  cam_model_.fromCameraInfo(info_msg);
  if (patternfound && cam_model_.fx() <= 0.0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info has no calibration (fx = 0), cannot estimate the checkerboard pose");
    patternfound = false;
  }

  if (patternfound) {
    if (params_.subpixelfit) {
      int winSize = params_.subpixelfit_window_size;
      cv::cornerSubPix(
        image_grey_, image_corners_, cv::Size(winSize, winSize), cv::Size(-1, -1),
        cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.1));
    }

    cv::Mat camera_matrix = cv::Mat(cam_model_.intrinsicMatrix());
    cv::Mat dist_coeff = cam_model_.distortionCoeffs().clone();
    if (params_.input_raw == false) {
      cv::Mat projection_matrix = cv::Mat(cam_model_.projectionMatrix());
      camera_matrix = projection_matrix(cv::Rect(0, 0, 3, 3)).clone();
      dist_coeff = cv::Mat::zeros(1, 5, CV_64F);
    }
    intrinsic_matrix_ = cv::Mat_<double>::eye(4, 4);
    cv::Mat intrinsic_3x3 = intrinsic_matrix_(cv::Rect(0, 0, 3, 3));
    camera_matrix.copyTo(intrinsic_3x3);

    const double & fx = intrinsic_matrix_(0, 0);
    const double & fy = intrinsic_matrix_(1, 1);
    const double & cx = intrinsic_matrix_(0, 2);
    const double & cy = intrinsic_matrix_(1, 2);
    double f = (fx + fy) / 2.;

    cv::Vec3d rotation_vec;
    cv::Vec3d translation_vec;
    cv::solvePnP(object_corners_, image_corners_, intrinsic_3x3, dist_coeff, rotation_vec, translation_vec);

    // generate rotation matrix from vector
    extrinsic_matrix_ = cv::Mat_<double>::eye(4, 4);
    extrinsic_matrix_(0, 3) = translation_vec(0);
    extrinsic_matrix_(1, 3) = translation_vec(1);
    extrinsic_matrix_(2, 3) = translation_vec(2);
    cv::Mat rotation_matrix;
    cv::Rodrigues(rotation_vec, rotation_matrix);
    cv::Mat extrinsic_3x3 = extrinsic_matrix_(cv::Rect(0, 0, 3, 3));
    rotation_matrix.copyTo(extrinsic_3x3);
    projection_matrix_ = intrinsic_matrix_ * extrinsic_matrix_;

    // pose of the checkerboard in the camera frame
    tf2::Matrix3x3 R(
      extrinsic_matrix_(0, 0), extrinsic_matrix_(0, 1), extrinsic_matrix_(0, 2),
      extrinsic_matrix_(1, 0), extrinsic_matrix_(1, 1), extrinsic_matrix_(1, 2),
      extrinsic_matrix_(2, 0), extrinsic_matrix_(2, 1), extrinsic_matrix_(2, 2));
    tf2::Quaternion q;
    R.getRotation(q);
    geometry_msgs::msg::Pose pose;
    pose.position.x = translation_vec(0);
    pose.position.y = translation_vec(1);
    pose.position.z = translation_vec(2);
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();

    if (params_.publish_tf) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = image_msg->header;
      transform.child_frame_id = params_.frame_id;
      transform.transform.translation.x = pose.position.x;
      transform.transform.translation.y = pose.position.y;
      transform.transform.translation.z = pose.position.z;
      transform.transform.rotation = pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
    if (params_.publish_marker) {
      marker_msgs::msg::MarkerDetection marker_detection;
      marker_detection.header = image_msg->header;
      marker_detection.distance_min = (f * params_.checkerboard_square_size * (params_.checkerboard_columns + 1)) / (2.0 * cx);
      marker_detection.distance_max = (f * params_.checkerboard_square_size) / params_.checkerboard_min_square_size;
      marker_detection.distance_max_id = 0;  // TODO
      marker_detection.view_direction.x = 0;  // TODO
      marker_detection.view_direction.y = 0;  // TODO
      marker_detection.view_direction.z = 0;  // TODO
      marker_detection.view_direction.w = 1;  // TODO
      marker_detection.fov_horizontal = 2.0 * std::atan2(cx, fx);
      marker_detection.fov_vertical = 2.0 * std::atan2(cy, fy);
      marker_detection.type = "checkerboard";
      marker_detection.markers.resize(1);
      marker_detection.markers[0].pose = pose;
      pub_markers_->publish(marker_detection);
    }
    if (params_.publish_fiducials) {
      marker_msgs::msg::FiducialDetection fiducial_detection;
      fiducial_detection.header = image_msg->header;
      fiducial_detection.camera_d.assign(dist_coeff.begin<double>(), dist_coeff.end<double>());
      for (size_t r = 0; r < 3; r++) {
        for (size_t c = 0; c < 3; c++) {
          fiducial_detection.camera_k[r * 3 + c] = intrinsic_matrix_(r, c);
        }
      }
      fiducial_detection.type = "checkerboard";
      fiducial_detection.fiducial.resize(1);
      marker_msgs::msg::Fiducial & fiducial = fiducial_detection.fiducial[0];
      fiducial.object_points.resize(object_corners_.size());
      fiducial.image_points.resize(image_corners_.size());
      for (size_t i = 0; i < object_corners_.size(); i++) {
        fiducial.object_points[i].x = object_corners_[i].x;
        fiducial.object_points[i].y = object_corners_[i].y;
        fiducial.object_points[i].z = object_corners_[i].z;
        fiducial.image_points[i].x = image_corners_[i].x;
        fiducial.image_points[i].y = image_corners_[i].y;
      }
      pub_fiducials_->publish(fiducial_detection);
    }
    if (params_.publish_pose) {
      geometry_msgs::msg::PoseStamped pose_stamped;
      pose_stamped.header = image_msg->header;
      pose_stamped.pose = pose;
      pub_pose_->publish(pose_stamped);
    }
    if (params_.show_camera_image) {
      drawAxes();
    }
  }
  if (params_.show_camera_image) {
    cv::drawChessboardCorners(image_rgb_, patternsize, cv::Mat(image_corners_), patternfound);
    cv::imshow(get_fully_qualified_name(), image_rgb_);
    cv::waitKey(params_.show_camera_image_waitkey);
  }
}

void CheckerboardNode::drawAxes()
{
  double size = params_.checkerboard_square_size * std::max(params_.checkerboard_columns, params_.checkerboard_rows);

  auto project = [this](double x, double y, double z) {
      cv::Mat_<double> p = projection_matrix_ * (cv::Mat_<double>(4, 1) << x, y, z, 1);
      return cv::Point2d(p(0, 0) / p(2, 0), p(1, 0) / p(2, 0));
    };
  const int font = cv::FONT_HERSHEY_SIMPLEX;
  const double font_scale = 1.0;
  const int thickness = 1;
  const int line_type = cv::LINE_AA;
  const int line_thickness = 3;

  cv::Point2d pi0 = project(0, 0, 0);
  cv::circle(image_rgb_, pi0, 3, cv::Scalar(255, 255, 255));

  struct Axis {const char * name; double x, y, z; cv::Scalar color;};  // color in BGR
  const Axis axes[] = {
    {"X", size, 0, 0, cv::Scalar(0, 0, 255)},
    {"Y", 0, size, 0, cv::Scalar(0, 255, 0)},
    {"Z", 0, 0, size, cv::Scalar(255, 0, 0)}};
  for (const auto & axis : axes) {
    cv::Point2d pi = project(axis.x, axis.y, axis.z);
    cv::circle(image_rgb_, pi, 3, axis.color);
    cv::putText(image_rgb_, axis.name, pi, font, font_scale, axis.color, thickness, line_type);
    cv::line(image_rgb_, pi0, pi, axis.color, line_thickness);
  }
}

}  // namespace tuw_checkerboard

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(tuw_checkerboard::CheckerboardNode)
