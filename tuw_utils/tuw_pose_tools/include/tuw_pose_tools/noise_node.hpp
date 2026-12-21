#ifndef TUW_POSE_TOOLS__NOISE_NODE_HPP_
#define TUW_POSE_TOOLS__NOISE_NODE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <random>
#include <memory>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace tuw_pose_tools {
class PoseNoise : public rclcpp::Node {
  public:
    explicit PoseNoise(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  private:
    void control_timer_cb();

    void callback_pose(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
    void callback_parameter_change(const rcl_interfaces::msg::ParameterEvent &parameter_event);

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;

    // Parameters
    std::string frame_id_;  // target frame to use for the noise model if empty the message frame is used
    double skip_rate_;      // rate how often pose is not published
    double noise_radius_;   // constant distance noise sigma
    double noise_angle_;    // constant angle noise sigma
    double sigma_radius_;   // distance noise sigma (scale with distance)
    double sigma_angle_;    // angle noise sigma (scale with inverse distance)
    double fov_phi_;      // field of view horizontal/azimuthal angle
    double fov_theta_;    // field of view polar angle
    double max_r_;         // maximum detection range
    double min_r_;         // minimum detection range
    bool publish_pose_;    // publish the noisy pose on pose (startup only)
    bool publish_point_;   // publish the noisy position on point (startup only)

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_point_;

    // tf to transform the input pose into frame_id_ (only used if frame_id_ is not empty)
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::shared_ptr<rclcpp::ParameterEventHandler> sub_param_;
    std::shared_ptr<rclcpp::ParameterEventCallbackHandle> cb_handle_;

    std::mt19937 gen_;
    std::normal_distribution<double> dist_;
    std::uniform_real_distribution<double> dist_uniform_;
};

} // namespace tuw_pose_tools

RCLCPP_COMPONENTS_REGISTER_NODE(tuw_pose_tools::PoseNoise)
#endif // TUW_POSE_TOOLS__NOISE_NODE_HPP_
