#include "tuw_selfloc/ekf2d_node.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <set>
#include <string>

#include "ament_index_cpp/get_package_share_path.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tuw_selfloc/ekf2d_plot.hpp"

using namespace tuw_selfloc;

namespace
{
double yaw_of(const tf2::Quaternion & q)
{
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  return yaw;
}

tf2::Transform to_transform(double x, double y, double yaw)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  return tf2::Transform(q, tf2::Vector3(x, y, 0.0));
}

// 2D pose of a transform: x, y and the rotation about z
EKF2D::Vec3 to_pose2d(const tf2::Transform & t)
{
  return EKF2D::Vec3(t.getOrigin().x(), t.getOrigin().y(), yaw_of(t.getRotation()));
}
}  // namespace

EKF2DNode::EKF2DNode(const rclcpp::NodeOptions & options) : Node("ekf2D", options)
{
  declare_parameters();

  // known markers
  if (!std::filesystem::exists(known_markers_)) {
    RCLCPP_FATAL(this->get_logger(), "known markers file does not exist: %s", known_markers_.c_str());
    throw std::runtime_error("known markers file does not exist: " + known_markers_);
  }
  try {
    markers_hdl_.load(known_markers_);
  } catch (const std::runtime_error & ex) {
    RCLCPP_FATAL(this->get_logger(), "%s", ex.what());
    throw;
  }
  RCLCPP_INFO(
    this->get_logger(), "%zu known markers (%s, size %.3f m) in frame [%s], environment size %.2f m, loaded from %s",
    markers_hdl_.markers().markers.size(), markers_hdl_.marker_dict().c_str(), markers_hdl_.size(),
    markers_hdl_.markers().header.frame_id.c_str(), markers_hdl_.environment_size(), known_markers_.c_str());
  if (markers_hdl_.markers().header.frame_id != map_frame_) {
    RCLCPP_WARN(
      this->get_logger(), "known markers are in frame [%s] but map_frame is [%s], both are assumed to be identical",
      markers_hdl_.markers().header.frame_id.c_str(), map_frame_.c_str());
  }

  // initial state
  {
    const double x = this->get_parameter("initial_x").as_double();
    const double y = this->get_parameter("initial_y").as_double();
    const double yaw = this->get_parameter("initial_yaw").as_double();
    initial_sigma_xy_ = this->get_parameter("initial_sigma_xy").as_double();
    initial_sigma_yaw_ = this->get_parameter("initial_sigma_yaw").as_double();
    const double sxy = initial_sigma_xy_;
    const double syaw = initial_sigma_yaw_;
    EKF2D::Mat3 sigma = EKF2D::Mat3::Zero();
    sigma.diagonal() << sxy * sxy, sxy * sxy, syaw * syaw;
    if (plot_) {
      auto plot = std::make_shared<EKF2DPlot>();  // EKF2D with plotting
      std::vector<EKF2DPlot::KnownMarker> known;
      for (const auto & m : markers_hdl_.markers().markers) {
        const auto & q = m.marker.pose.orientation;
        known.push_back({m.marker.ids.empty() ? -1 : m.marker.ids[0],
          EKF2D::Vec3(m.marker.pose.position.x, m.marker.pose.position.y, yaw_of(tf2::Quaternion(q.x, q.y, q.z, q.w)))});
      }
      plot->set_known_markers(known);
      ekf_ = plot;
    } else {
      ekf_ = std::make_shared<EKF2D>();
    }
    ekf_->init(EKF2D::Vec3(x, y, yaw), sigma);
    ekf_->update();
    RCLCPP_INFO(this->get_logger(), "initial pose x = %.3f, y = %.3f, yaw = %.3f (sigma xy = %.3f, yaw = %.3f)", x, y, yaw, sxy, syaw);
  }

  // tf
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

  // plotting thread, started before the subscriptions are made, it calls ekf_->draw()
  if (plot_) {
    thread_plotting_ = std::thread(&EKF2D::draw, ekf_);
  }

  try {
    pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 10);
    sub_marker_ = this->create_subscription<marker_msgs::msg::MarkerDetection>(
      "marker", 10, std::bind(&EKF2DNode::callback_marker, this, std::placeholders::_1));
    sub_initialpose_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "initialpose", 10, std::bind(&EKF2DNode::callback_initialpose, this, std::placeholders::_1));

    const double tf_rate = this->get_parameter("tf_rate").as_double();
    if (tf_rate > 0.0) {
      timer_tf_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / tf_rate), std::bind(&EKF2DNode::callback_tf_timer, this));
    }
  } catch (...) {
    // the destructor does not run if the constructor throws, so stop the thread here
    stop_plotting();
    throw;
  }

  RCLCPP_INFO(
    this->get_logger(), "node ready, waiting for marker detections on [%s], publishing [%s] and tf %s -> %s", sub_marker_->get_topic_name(),
    pub_pose_->get_topic_name(), map_frame_.c_str(), odom_frame_.c_str());
}

EKF2DNode::~EKF2DNode()
{
  stop_plotting();
}

void EKF2DNode::stop_plotting()
{
  if (auto plot = std::dynamic_pointer_cast<EKF2DPlot>(ekf_)) {
    plot->stop();
  }
  if (thread_plotting_.joinable()) {
    thread_plotting_.join();
  }
}

void EKF2DNode::declare_parameters()
{
  auto startup_only = [](const std::string & description) {
      auto d = rcl_interfaces::msg::ParameterDescriptor{};
      d.description = description + " (startup only)";
      d.read_only = true;
      return d;
    };
  // noise parameters with a range, they can be changed while the filter is running
  auto declare_noise = [this](const char * name, double default_value, const char * description, double max) {
      auto d = rcl_interfaces::msg::ParameterDescriptor{};
      rcl_interfaces::msg::FloatingPointRange range;
      range.set__from_value(0.0).set__to_value(max).set__step(0.0);
      d.floating_point_range = {range};
      d.description = description;
      this->declare_parameter<double>(name, default_value, d);
    };

  // default: installed copy of config/selfloc/known_markers.yml
  const std::string default_known_markers = (ament_index_cpp::get_package_share_path("tuw_selfloc") / "config" / "selfloc" / "known_markers.yml").string();
  known_markers_ = this->declare_parameter<std::string>("known_markers", default_known_markers, startup_only("path to the yaml file with the known marker poses"));
  map_frame_ = this->declare_parameter<std::string>("map_frame", "map", startup_only("frame of the estimated pose and the known markers"));
  odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom", startup_only("odometry frame, the node publishes the tf map_frame -> odom_frame"));
  base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link", startup_only("robot frame"));
  this->declare_parameter<double>("tf_rate", 20.0, startup_only("rate [Hz] of the map_frame -> odom_frame tf (0 = no tf)"));
  transform_tolerance_ = this->declare_parameter<double>("transform_tolerance", 0.1, startup_only("future dating [s] of the published tf"));
  this->declare_parameter<double>("initial_x", 0.0, startup_only("initial x [m]"));
  this->declare_parameter<double>("initial_y", 0.0, startup_only("initial y [m]"));
  this->declare_parameter<double>("initial_yaw", 0.0, startup_only("initial yaw [rad]"));
  this->declare_parameter<double>("initial_sigma_xy", 0.5, startup_only("initial std. dev. of x and y [m]"));
  this->declare_parameter<double>("initial_sigma_yaw", 0.5, startup_only("initial std. dev. of yaw [rad]"));
  plot_ = this->declare_parameter<bool>("plot", true, startup_only("true: EKF2DPlot with plotting thread, false: plain EKF2D"));

  // motion noise: std. dev. grow linearly with the motion between two filter steps
  declare_noise("alpha1", 0.1, "motion noise: rotation noise from rotation [rad/rad]", 2.0);
  declare_noise("alpha2", 0.05, "motion noise: rotation noise from translation [rad/m]", 2.0);
  declare_noise("alpha3", 0.05, "motion noise: translation noise from translation [m/m]", 2.0);
  declare_noise("alpha4", 0.01, "motion noise: translation noise from rotation [m/rad]", 2.0);
  // measurement noise
  declare_noise("sigma_range", 0.02, "measurement noise: constant range std. dev. [m]", 1.0);
  declare_noise("sigma_range_rel", 0.05, "measurement noise: range std. dev. growing with the distance [m/m]", 1.0);
  declare_noise("sigma_bearing", 0.03, "measurement noise: bearing std. dev. [rad]", 1.0);
  declare_noise("sigma_orientation", 0.2, "measurement noise: marker orientation std. dev. [rad]", 3.2);
  declare_noise("mahalanobis_gate", 11.34, "measurements with a squared Mahalanobis distance above are rejected (0 = off, 11.34 = 99% for 3 dof)", 1000.0);
  auto d_use_orientation = rcl_interfaces::msg::ParameterDescriptor{};
  d_use_orientation.description = "use the measured marker orientation in the correction (else only range and bearing)";
  this->declare_parameter<bool>("use_orientation", true, d_use_orientation);
  auto d_recovery = rcl_interfaces::msg::ParameterDescriptor{};
  d_recovery.description =
    "if known markers are seen but all are rejected for this number of frames in a row, "
    "the uncertainty is inflated by initial_sigma_xy and initial_sigma_yaw (0 = off)";
  rcl_interfaces::msg::IntegerRange recovery_range;
  recovery_range.set__from_value(0).set__to_value(1000).set__step(1);
  d_recovery.integer_range = {recovery_range};
  this->declare_parameter<int>("recovery_frames", 10, d_recovery);

  read_noise_parameters();

  on_set_parameters_handle_ = this->add_on_set_parameters_callback(std::bind(&EKF2DNode::callback_validate_parameters, this, std::placeholders::_1));
  post_set_parameters_handle_ = this->add_post_set_parameters_callback(std::bind(&EKF2DNode::callback_post_set_parameters, this, std::placeholders::_1));
}

void EKF2DNode::read_noise_parameters()
{
  std::lock_guard<std::mutex> lock(mutex_);
  motion_noise_.alpha1 = this->get_parameter("alpha1").as_double();
  motion_noise_.alpha2 = this->get_parameter("alpha2").as_double();
  motion_noise_.alpha3 = this->get_parameter("alpha3").as_double();
  motion_noise_.alpha4 = this->get_parameter("alpha4").as_double();
  measurement_noise_.sigma_range = this->get_parameter("sigma_range").as_double();
  measurement_noise_.sigma_range_rel = this->get_parameter("sigma_range_rel").as_double();
  measurement_noise_.sigma_bearing = this->get_parameter("sigma_bearing").as_double();
  measurement_noise_.sigma_orientation = this->get_parameter("sigma_orientation").as_double();
  measurement_noise_.gate = this->get_parameter("mahalanobis_gate").as_double();
  measurement_noise_.use_orientation = this->get_parameter("use_orientation").as_bool();
  recovery_frames_ = static_cast<int>(this->get_parameter("recovery_frames").as_int());
}

rcl_interfaces::msg::SetParametersResult EKF2DNode::callback_validate_parameters(const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & p : parameters) {
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE && p.as_double() < 0.0) {
      result.successful = false;
      result.reason = p.get_name() + " must not be negative";
    }
  }
  // angular noise of zero would make the innovation covariance singular for a certain map
  for (const auto & p : parameters) {
    if ((p.get_name() == "sigma_bearing" || p.get_name() == "sigma_orientation") && p.as_double() <= 0.0) {
      result.successful = false;
      result.reason = p.get_name() + " must be greater than zero";
    }
  }
  return result;
}

void EKF2DNode::callback_post_set_parameters(const std::vector<rclcpp::Parameter> & parameters)
{
  static const std::set<std::string> noise_parameters = {
    "alpha1", "alpha2", "alpha3", "alpha4", "sigma_range", "sigma_range_rel", "sigma_bearing", "sigma_orientation", "mahalanobis_gate", "use_orientation", "recovery_frames"};
  read_noise_parameters();
  for (const auto & p : parameters) {
    if (noise_parameters.count(p.get_name())) {
      RCLCPP_INFO(this->get_logger(), "parameter %s = %s", p.get_name().c_str(), p.value_to_string().c_str());
    }
  }
}

bool EKF2DNode::predict(const rclcpp::Time & stamp, tf2::Transform & odom_to_base)
{
  geometry_msgs::msg::TransformStamped tf_odom_base;
  try {
    tf_odom_base = tf_buffer_->lookupTransform(odom_frame_, base_frame_, stamp, rclcpp::Duration::from_seconds(0.1));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "no odometry %s -> %s: %s", odom_frame_.c_str(), base_frame_.c_str(), ex.what());
    return false;
  }
  tf2::fromMsg(tf_odom_base.transform, odom_to_base);
  // project the odometry pose to 2D
  const EKF2D::Vec3 odom = to_pose2d(odom_to_base);
  odom_to_base = to_transform(odom[0], odom[1], odom[2]);

  if (odom_initialized_ && stamp < stamp_last_) {
    RCLCPP_WARN(this->get_logger(), "time jumped back (simulation reset?), restarting the odometry");
    odom_initialized_ = false;
  }
  if (odom_initialized_) {
    // odometry increment expressed in the robot frame of the last step
    const EKF2D::Vec3 u = to_pose2d(odom_to_base_last_.inverse() * odom_to_base);
    ekf_->predict(u, motion_noise_);
  }
  odom_to_base_last_ = odom_to_base;
  stamp_last_ = stamp;
  odom_initialized_ = true;
  return true;
}

void EKF2DNode::callback_marker(const marker_msgs::msg::MarkerDetection::SharedPtr msg)
{
  RCLCPP_INFO_ONCE(this->get_logger(), "first marker detection received");
  const rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());

  std::lock_guard<std::mutex> lock(mutex_);

  tf2::Transform odom_to_base;
  if (!predict(stamp, odom_to_base)) {
    return;
  }

  // sensor pose on the robot (only needed if there are markers, empty detections may have a different frame)
  bool have_sensor = false;
  tf2::Transform base_to_sensor;
  int applied = 0;
  int gated = 0;
  for (const auto & marker : msg->markers) {
    if (marker.ids.empty()) {
      continue;
    }
    const auto * known = markers_hdl_.find(marker.ids[0]);
    if (known == nullptr) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "marker %d is not a known marker, ignored", marker.ids[0]);
      continue;
    }
    if (!have_sensor) {
      try {
        auto t = tf_buffer_->lookupTransform(base_frame_, msg->header.frame_id, stamp, rclcpp::Duration::from_seconds(0.1));
        tf2::fromMsg(t.transform, base_to_sensor);
        have_sensor = true;
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "no tf %s -> %s: %s", base_frame_.c_str(), msg->header.frame_id.c_str(), ex.what());
        break;
      }
    }

    // marker in the robot frame
    tf2::Transform sensor_to_marker;
    tf2::fromMsg(marker.pose, sensor_to_marker);
    const tf2::Transform base_to_marker = base_to_sensor * sensor_to_marker;
    const tf2::Vector3 & p = base_to_marker.getOrigin();
    // a detected marker has its z-axis pointing out of the marker face (OpenCV aruco convention)
    const tf2::Vector3 normal = base_to_marker.getBasis() * tf2::Vector3(0.0, 0.0, 1.0);

    EKF2D::Measurement z;
    z.range = std::hypot(p.x(), p.y());
    z.bearing = std::atan2(p.y(), p.x());
    z.orientation = std::atan2(normal.y(), normal.x());

    // known marker: 2D pose and covariance of x, y, yaw
    EKF2D::Landmark landmark;
    const auto & kp = known->marker.pose;
    landmark.pose = EKF2D::Vec3(kp.position.x, kp.position.y, yaw_of(tf2::Quaternion(kp.orientation.x, kp.orientation.y, kp.orientation.z, kp.orientation.w)));
    const auto & c = known->covariance;
    const int idx[3] = {0, 1, 5};  // x, y, rotation about z in the 6x6 covariance
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        landmark.cov(i, j) = c[idx[i] * 6 + idx[j]];
      }
    }

    double d2 = 0.0;
    const auto result = ekf_->correct(z, landmark, measurement_noise_, &d2);
    if (result == EKF2D::Result::applied) {
      applied++;
    } else {
      if (result == EKF2D::Result::rejected_gate) {
        gated++;
      }
      RCLCPP_DEBUG(
        this->get_logger(), "marker %d rejected (%s, mahalanobis^2 = %.2f)", marker.ids[0],
        result == EKF2D::Result::rejected_gate ? "gate" : "invalid", d2);
    }
  }
  RCLCPP_DEBUG(this->get_logger(), "%d of %zu markers used", applied, msg->markers.size());

  // recovery: if known markers are seen but all of them are rejected by the gate for several frames in a row,
  // the filter is most likely overconfident (e.g. odometry slip), so the uncertainty is inflated to open the gate again
  if (applied > 0) {
    rejected_frames_ = 0;
  } else if (gated > 0) {
    rejected_frames_++;
    if (recovery_frames_ > 0 && rejected_frames_ >= recovery_frames_) {
      EKF2D::Mat3 q = EKF2D::Mat3::Zero();
      q.diagonal() << initial_sigma_xy_ * initial_sigma_xy_, initial_sigma_xy_ * initial_sigma_xy_, initial_sigma_yaw_ * initial_sigma_yaw_;
      ekf_->add_uncertainty(q);
      RCLCPP_WARN(
        this->get_logger(), "all markers rejected for %d frames, uncertainty inflated (sigma xy += %.3f m, yaw += %.3f rad)", rejected_frames_,
        initial_sigma_xy_, initial_sigma_yaw_);
      rejected_frames_ = 0;
    }
  }

  publish(stamp, odom_to_base);
}

void EKF2DNode::publish(const rclcpp::Time & stamp, const tf2::Transform & odom_to_base)
{
  const EKF2D::Vec3 & mu = ekf_->mu();
  const tf2::Transform map_to_base = to_transform(mu[0], mu[1], mu[2]);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = map_frame_;
  tf2::toMsg(map_to_base, pose.pose);
  pub_pose_->publish(pose);

  // map -> odom = map -> base * (odom -> base)^-1
  map_to_odom_ = map_to_base * odom_to_base.inverse();
  map_to_odom_valid_ = true;

  ekf_->update();  // e.g. EKF2DPlot copies the new state for drawing
}

void EKF2DNode::callback_initialpose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
    RCLCPP_WARN(this->get_logger(), "initialpose in frame [%s] ignored, expected [%s]", msg->header.frame_id.c_str(), map_frame_.c_str());
    return;
  }
  const auto & p = msg->pose.pose;
  const double yaw = yaw_of(tf2::Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w));
  EKF2D::Mat3 sigma = EKF2D::Mat3::Zero();
  const int idx[3] = {0, 1, 5};
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      sigma(i, j) = msg->pose.covariance[idx[i] * 6 + idx[j]];
    }
  }
  // rviz sends small covariances, keep a minimum uncertainty so the filter can still converge
  sigma(0, 0) = std::max(sigma(0, 0), initial_sigma_xy_ * initial_sigma_xy_);
  sigma(1, 1) = std::max(sigma(1, 1), initial_sigma_xy_ * initial_sigma_xy_);
  sigma(2, 2) = std::max(sigma(2, 2), initial_sigma_yaw_ * initial_sigma_yaw_);

  std::lock_guard<std::mutex> lock(mutex_);
  ekf_->init(EKF2D::Vec3(p.position.x, p.position.y, yaw), sigma);
  ekf_->update();
  rejected_frames_ = 0;
  if (odom_initialized_) {
    publish(stamp_last_, odom_to_base_last_);
  }
  RCLCPP_INFO(this->get_logger(), "filter reset to x = %.3f, y = %.3f, yaw = %.3f", p.position.x, p.position.y, yaw);
}

void EKF2DNode::callback_tf_timer()
{
  geometry_msgs::msg::TransformStamped t;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!map_to_odom_valid_) {
      return;
    }
    t.transform = tf2::toMsg(map_to_odom_);
  }
  // future dated, like amcl, so lookups of map -> base_frame at the newest odometry succeed
  t.header.stamp = this->get_clock()->now() + rclcpp::Duration::from_seconds(transform_tolerance_);
  t.header.frame_id = map_frame_;
  t.child_frame_id = odom_frame_;
  tf_broadcaster_->sendTransform(t);
}

RCLCPP_COMPONENTS_REGISTER_NODE(tuw_selfloc::EKF2DNode)
