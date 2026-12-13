#include "tuw_selfloc_ekf2d/markers_hdl.hpp"

#include <set>
#include <stdexcept>

#include "tf2/LinearMath/Quaternion.hpp"
#include "yaml-cpp/yaml.h"

using namespace tuw_selfloc_ekf2d;

void MarkersHdl::load(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception & ex) {
    throw std::runtime_error("cannot read known markers file [" + path + "]: " + ex.what());
  }

  marker_msgs::msg::MarkerWithCovarianceArray markers;
  std::string marker_dict;
  double size = 0.0;
  double environment_size = 5.0;
  try {
    markers.header.frame_id = root["frame_id"].as<std::string>();
    marker_dict = root["marker_dict"] ? root["marker_dict"].as<std::string>() : "";
    size = root["size"] ? root["size"].as<double>() : 0.0;
    environment_size = root["environment_size"] ? root["environment_size"].as<double>() : 5.0;
    const double sigma_position = root["sigma_position"] ? root["sigma_position"].as<double>() : 0.0;
    const double sigma_yaw = root["sigma_yaw"] ? root["sigma_yaw"].as<double>() : 0.0;

    const YAML::Node & list = root["markers"];
    if (!list || !list.IsSequence()) {
      throw std::runtime_error("no 'markers' list");
    }

    std::set<int> ids;
    for (const auto & entry : list) {
      const int id = entry["id"].as<int>();
      if (!ids.insert(id).second) {
        throw std::runtime_error("marker id " + std::to_string(id) + " is defined twice");
      }

      marker_msgs::msg::MarkerWithCovariance m;
      m.marker.ids.push_back(id);
      m.marker.ids_confidence.push_back(1.0);
      m.marker.pose.position.x = entry["x"].as<double>();
      m.marker.pose.position.y = entry["y"].as<double>();
      m.marker.pose.position.z = entry["z"] ? entry["z"].as<double>() : 0.0;

      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, entry["yaw"].as<double>());
      m.marker.pose.orientation.x = q.x();
      m.marker.pose.orientation.y = q.y();
      m.marker.pose.orientation.z = q.z();
      m.marker.pose.orientation.w = q.w();

      // row-major 6x6: x, y, z, rot X, rot Y, rot Z
      m.covariance.fill(0.0);
      m.covariance[0 * 6 + 0] = sigma_position * sigma_position;
      m.covariance[1 * 6 + 1] = sigma_position * sigma_position;
      m.covariance[2 * 6 + 2] = sigma_position * sigma_position;
      m.covariance[5 * 6 + 5] = sigma_yaw * sigma_yaw;

      markers.markers.push_back(m);
    }
  } catch (const YAML::Exception & ex) {
    throw std::runtime_error("malformed known markers file [" + path + "]: " + ex.what());
  } catch (const std::runtime_error & ex) {
    throw std::runtime_error("malformed known markers file [" + path + "]: " + ex.what());
  }

  // only replace the current markers once the whole file was read successfully
  markers_ = std::move(markers);
  marker_dict_ = marker_dict;
  size_ = size;
  environment_size_ = environment_size;
  path_ = path;
}

const marker_msgs::msg::MarkerWithCovariance * MarkersHdl::find(int id) const
{
  for (const auto & m : markers_.markers) {
    if (!m.marker.ids.empty() && m.marker.ids[0] == id) {
      return &m;
    }
  }
  return nullptr;
}
