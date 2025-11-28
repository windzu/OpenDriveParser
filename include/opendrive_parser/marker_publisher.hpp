#pragma once

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "opendrive_parser/opendrive_parser.hpp"

namespace opendrive_parser {

/**
 * @brief Configuration for ROS marker publishing
 */
struct MarkerConfig {
  std::string frame_id = "map";

  // What to publish
  bool publish_reference_lines = true;
  bool publish_lane_boundaries = true;
  bool publish_road_marks = true;

  // Marker heights (z offset for visualization)
  double reference_line_z = 0.0;
  double lane_boundary_z = 0.05;
  double road_mark_z = 0.1;

  // Line widths
  double reference_line_width = 0.1;
  double lane_boundary_width = 0.15;
  double road_mark_width = 0.15;
};

/**
 * @brief Class to publish OpenDRIVE data as ROS visualization markers
 */
class MarkerPublisher {
 public:
  MarkerPublisher(rclcpp::Node* node);
  ~MarkerPublisher() = default;

  /**
   * @brief Set marker configuration
   */
  void setConfig(const MarkerConfig& config) { config_ = config; }

  /**
   * @brief Get current configuration
   */
  MarkerConfig& getConfig() { return config_; }

  /**
   * @brief Publish markers from parsed data
   * @param parser The OpenDrive parser with loaded data
   */
  void publish(const OpenDriveParser& parser);

 private:
  /**
   * @brief Create reference line markers
   */
  void createReferenceLineMarkers(visualization_msgs::msg::MarkerArray& markers,
                                  const std::vector<RoadData>& roads,
                                  int& marker_id);

  /**
   * @brief Create lane boundary markers
   */
  void createLaneBoundaryMarkers(visualization_msgs::msg::MarkerArray& markers,
                                 const std::vector<RoadData>& roads,
                                 int& marker_id);

  /**
   * @brief Create road mark markers
   */
  void createRoadMarkMarkers(visualization_msgs::msg::MarkerArray& markers,
                             const std::vector<RoadData>& roads,
                             int& marker_id);

  /**
   * @brief Create a line strip marker
   */
  visualization_msgs::msg::Marker createLineStripMarker(
      int id, const std::string& ns,
      const std::vector<std::array<double, 3>>& points, double z_offset,
      double width, float r, float g, float b, float a);

  rclcpp::Node* node_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      marker_pub_;
  MarkerConfig config_;
};

}  // namespace opendrive_parser
