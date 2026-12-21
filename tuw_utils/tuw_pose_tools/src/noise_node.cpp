#include "tuw_pose_tools/noise_node.hpp"
#include <cmath>
#include <string>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace tuw_pose_tools;

PoseNoise::PoseNoise(const rclcpp::NodeOptions &options) : Node("pose_noise", options), dist_(0, 1.0), dist_uniform_(0.0, 1.0) {

    std::random_device rd;
    gen_.seed(rd());

    // Lambda to declare parameters with description and constraints
    auto declare_parameters_with_description =
        [this](const char *name, double default_value, const char *description, double min, double max, double step_size) {
            auto descriptor = rcl_interfaces::msg::ParameterDescriptor{};
            rcl_interfaces::msg::FloatingPointRange range;
            range.set__from_value(min).set__to_value(max).set__step(step_size);
            descriptor.floating_point_range = {range};
            descriptor.description = description;
            this->declare_parameter<double>(name, default_value, descriptor);
        };

    this->declare_parameter<std::string>("frame_id", "");
    declare_parameters_with_description("skip_rate", 0.1, "Rate how often pose is not published (1.0 = never, 0.0 = always)", 0.0, 1.0, 0.001);
    declare_parameters_with_description("noise_radius", 0.0005, "constant background noise on distance [meters]", 0.0, 0.2, 0.00001);
    declare_parameters_with_description("noise_angle", 0.0001, "constant background noise on angle [radians]", 0.0, 0.1, 0.00001);
    declare_parameters_with_description("sigma_angle", 0.002, "angle sigma: objects farther away are less noisy [radians]", 0.0, 0.01, 0.00001);
    declare_parameters_with_description("sigma_radius", 0.02, "distance sigma: objects closer are less noisy [meters]", 0.0, 1.0, 0.00001);
    declare_parameters_with_description("fov_theta", 1.0, "threshold on the angel [radians]", 0.0, 3.14, 0.0001);
    declare_parameters_with_description("fov_phi", 1.2, "horizontal/azimuthal detection angel [radians]", 0.0, 3.14, 0.0001);
    declare_parameters_with_description("min_r", 0.1, "minimum detection range [meters]", 0.0, 3.0, 0.001);
    declare_parameters_with_description("max_r", 2.0, "maximum detection range [meters]", 0.0, 10.0, 0.001);

    // read only: can only be set at startup, they decide which publishers (topics) are created
    auto descriptor_publish_pose = rcl_interfaces::msg::ParameterDescriptor{};
    descriptor_publish_pose.description = "publish the noisy pose (geometry_msgs/PoseStamped) on pose (startup only)";
    descriptor_publish_pose.read_only = true;
    this->declare_parameter<bool>("publish_pose", true, descriptor_publish_pose);
    auto descriptor_publish_point = rcl_interfaces::msg::ParameterDescriptor{};
    descriptor_publish_point.description = "publish the noisy position (geometry_msgs/PointStamped) on point (startup only)";
    descriptor_publish_point.read_only = true;
    this->declare_parameter<bool>("publish_point", false, descriptor_publish_point);

    this->get_parameter("frame_id", frame_id_);
    this->get_parameter("skip_rate", skip_rate_);
    this->get_parameter("noise_radius", noise_radius_);
    this->get_parameter("noise_angle", noise_angle_);
    this->get_parameter("sigma_radius", sigma_radius_);
    this->get_parameter("sigma_angle", sigma_angle_);
    this->get_parameter("fov_phi", fov_phi_);
    this->get_parameter("fov_theta", fov_theta_);
    this->get_parameter("min_r", min_r_);
    this->get_parameter("max_r", max_r_);
    this->get_parameter("publish_pose", publish_pose_);
    this->get_parameter("publish_point", publish_point_);

    // tf listener, only needed if the pose is transformed into frame_id
    if (!frame_id_.empty()) {
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        RCLCPP_INFO(this->get_logger(), "input poses are transformed into frame [%s] before adding noise", frame_id_.c_str());
    }

    // Create a parameter subscriber that can be used to monitor parameter changes
    sub_param_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    cb_handle_ = sub_param_->add_parameter_event_callback(std::bind(&PoseNoise::callback_parameter_change, this, std::placeholders::_1));

    // a topic is only created if it is enabled
    if (publish_pose_) {
        pub_pose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 10);
    }
    if (publish_point_) {
        pub_point_ = this->create_publisher<geometry_msgs::msg::PointStamped>("point", 10);
    }
    if (!publish_pose_ && !publish_point_) {
        RCLCPP_WARN(this->get_logger(), "publish_pose and publish_point are false, nothing will be published");
    }

    sub_pose_ =
        this->create_subscription<geometry_msgs::msg::PoseStamped>("input", 10, std::bind(&PoseNoise::callback_pose, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "PoseNoise node ready");
}

void PoseNoise::callback_parameter_change(const rcl_interfaces::msg::ParameterEvent &parameter_event) {
    RCLCPP_INFO(this->get_logger(), "Received parameter event from node \"%s\"", parameter_event.node.c_str());

    for (const auto &p : parameter_event.changed_parameters) {
        RCLCPP_INFO(this->get_logger(),
                    "Inside event: \"%s\" changed to %s",
                    p.name.c_str(),
                    rclcpp::Parameter::from_parameter_msg(p).value_to_string().c_str());
    };
    this->get_parameter("skip_rate", skip_rate_);
    this->get_parameter("noise_radius", noise_radius_);
    this->get_parameter("noise_angle", noise_angle_);
    this->get_parameter("sigma_radius", sigma_radius_);
    this->get_parameter("sigma_angle", sigma_angle_);
    this->get_parameter("fov_phi", fov_phi_);
    this->get_parameter("fov_theta", fov_theta_);
    this->get_parameter("min_r", min_r_);
    this->get_parameter("max_r", max_r_);
}

void PoseNoise::callback_pose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {

    RCLCPP_INFO_ONCE(this->get_logger(), "callback pose at (%.3f, %.3f)", msg->pose.position.x, msg->pose.position.y);

    if (dist_uniform_(gen_) < skip_rate_) {
        return;
    }

    geometry_msgs::msg::PoseStamped out = *msg;

    // transform the pose into the target frame (the noise model is relative to the origin of frame_id)
    if (!frame_id_.empty() && msg->header.frame_id != frame_id_) {
        std::string error;
        if (!tf_buffer_->canTransform(frame_id_, msg->header.frame_id, msg->header.stamp, tf2::durationFromSec(0.05), &error)) {
            RCLCPP_WARN_THROTTLE(this->get_logger(),
                                 *this->get_clock(),
                                 5000,
                                 "no transform from [%s] to [%s] (does the frame exist?): %s",
                                 msg->header.frame_id.c_str(),
                                 frame_id_.c_str(),
                                 error.c_str());
            return;
        }
        try {
            out = tf_buffer_->transform(*msg, frame_id_);
        } catch (const tf2::TransformException &ex) {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "transform to [%s] failed: %s", frame_id_.c_str(), ex.what());
            return;
        }
    }

    auto &p = out.pose.position;

    double r = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
    double phi = 0.0;
    double theta = 0.0;
    double sample_phi = 0.0;
    double sample_theta = 0.0;
    double sample_radius = r * r * dist_(gen_) * sigma_radius_;
    if (r > 0.0) {
        theta = std::acos(p.z / r);
        phi = std::atan2(p.y, p.x);
        sample_theta = (1. / r * 1. / r) * dist_(gen_) * sigma_angle_;
        sample_phi = (1. / r * 1. / r) * dist_(gen_) * sigma_angle_;
    }

    // RCLCPP_INFO(this->get_logger(), "  r = %.3f, noise = %.3f, sigma = %.3f", r, dist_(gen_) * noise_radius_, sample_radius);
    // RCLCPP_INFO(this->get_logger(), "phi = %.3f, noise = %.3f, sigma = %.3f", phi, dist_(gen_) * sigma_angle_, sample_phi);

    double r_noisy = r + dist_(gen_) * noise_radius_ + sample_radius;
    double phi_noisy = phi + dist_(gen_) * noise_angle_ + sample_phi;
    double theta_noisy = theta + dist_(gen_) * noise_angle_ + sample_theta;

    if (r_noisy < min_r_ || r_noisy > max_r_) {
        return;
    }
    if (fabs(theta_noisy - M_PI_2) > fov_theta_ / 2.0) {
        return;
    }
    if (fabs(phi_noisy) > fov_theta_ / 2.0) {
        return;
    }
    out.pose.position.x = r_noisy * std::sin(theta_noisy) * std::cos(phi_noisy);
    out.pose.position.y = r_noisy * std::sin(theta_noisy) * std::sin(phi_noisy);
    out.pose.position.z = r_noisy * std::cos(theta_noisy);

    if (pub_pose_) {
        pub_pose_->publish(out);
    }
    if (pub_point_) {
        geometry_msgs::msg::PointStamped point;
        point.header = out.header;
        point.point = out.pose.position;
        pub_point_->publish(point);
    }
}
