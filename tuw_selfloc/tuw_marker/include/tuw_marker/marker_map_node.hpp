#ifndef TUW_MARKER__MARKER_MAP_NODE_HPP_
#define TUW_MARKER__MARKER_MAP_NODE_HPP_

#include <string>

#include "marker_msgs/msg/marker_with_covariance_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tuw_marker/markers_hdl.hpp"

namespace tuw_marker
{
/**
 * Publishes the known (landmark) markers of a markers.yml file.
 *
 * publishes:  marker/map (marker_msgs/MarkerWithCovarianceArray) every publish_period seconds,
 *             header.frame_id from the file, header.stamp = now
 * parameters: markers_file   (string, startup only) default: config/marker_map/default.yml of this package
 *             publish_period (double, startup only) [s], default 1.0
 */
class MarkerMapNode : public rclcpp::Node
{
public:
  explicit MarkerMapNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void callback_timer();

  MarkersHdl markers_hdl_;
  rclcpp::Publisher<marker_msgs::msg::MarkerWithCovarianceArray>::SharedPtr pub_markers_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace tuw_marker
#endif  // TUW_MARKER__MARKER_MAP_NODE_HPP_
