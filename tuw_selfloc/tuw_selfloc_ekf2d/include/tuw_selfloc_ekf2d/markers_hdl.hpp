#ifndef TUW_SELFLOC_EKF2D__MARKERS_HDL_HPP_
#define TUW_SELFLOC_EKF2D__MARKERS_HDL_HPP_

#include <string>

#include "marker_msgs/msg/marker_with_covariance.hpp"
#include "marker_msgs/msg/marker_with_covariance_array.hpp"

namespace tuw_selfloc_ekf2d
{
/**
 * Handles the known (landmark) markers.
 * Reads the known_markers.yml format (see config/selfloc/known_markers.yml)
 * into a marker_msgs/MarkerWithCovarianceArray.
 *
 * Each marker pose is stored as a 2D pose: position (x, y, z) and a rotation about z by yaw,
 * so the x-axis of the marker pose points in the direction the marker face is looking.
 * The covariance diagonal is filled with sigma_position (x, y, z) and sigma_yaw (rotation about z),
 * both optional in the file (default 0.0).
 * environment_size is optional as well (default 5.0).
 */
class MarkersHdl
{
public:
  MarkersHdl() = default;

  /**
   * Reads a known_markers.yml file and replaces the currently loaded markers.
   * @param path file to read
   * @throws std::runtime_error if the file cannot be read or is malformed
   */
  void load(const std::string & path);

  /// all known markers, header.frame_id is set from the file (stamp is zero)
  const marker_msgs::msg::MarkerWithCovarianceArray & markers() const {return markers_;}

  /// known marker with the given id or nullptr if there is none
  const marker_msgs::msg::MarkerWithCovariance * find(int id) const;

  /// marker dictionary name, e.g. "4X4_50"
  const std::string & marker_dict() const {return marker_dict_;}

  /// side length of the marker square [m]
  double size() const {return size_;}

  /// side length of the environment the markers are placed in [m]
  double environment_size() const {return environment_size_;}

  /// file the markers were loaded from
  const std::string & path() const {return path_;}

private:
  marker_msgs::msg::MarkerWithCovarianceArray markers_;
  std::string marker_dict_;
  double size_ = 0.0;
  double environment_size_ = 5.0;
  std::string path_;
};

}  // namespace tuw_selfloc_ekf2d
#endif  // TUW_SELFLOC_EKF2D__MARKERS_HDL_HPP_
