#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>
#include <visualization_msgs/msg/marker_array.hpp>

#include "Lane.h"
#include "LaneSection.h"
#include "OpenDriveMap.h"
#include "Road.h"

namespace opendrive_parser {

/**
 * @brief Structure to hold parsed road data for visualization
 */
struct RoadData {
  std::string road_id;
  std::string road_name;
  double length;

  // Reference line points (center line of the road)
  std::vector<std::array<double, 3>> ref_line_points;

  // Lane boundaries for each lane
  struct LaneData {
    int lane_id;
    std::string lane_type;
    std::vector<std::array<double, 3>> inner_boundary;  // Inner boundary points
    std::vector<std::array<double, 3>> outer_boundary;  // Outer boundary points
    std::vector<std::array<double, 3>> road_marks;      // Road mark points
    std::string road_mark_type;                         // broken, solid, etc.
    std::string road_mark_color;                        // white, yellow, etc.
  };

  std::vector<LaneData> lanes;
};

/**
 * @brief Structure to hold junction data
 */
struct JunctionData {
  std::string junction_id;
  std::string junction_name;
  std::vector<std::string> connecting_roads;
};

/**
 * @brief Class to parse OpenDRIVE files using libOpenDRIVE
 */
class OpenDriveParser {
 public:
  OpenDriveParser();
  ~OpenDriveParser() = default;

  /**
   * @brief Load and parse an OpenDRIVE file
   * @param file_path Path to the .xodr file
   * @param eps Epsilon for line approximation (smaller = more points)
   * @return true if parsing successful
   */
  bool loadFile(const std::string& file_path, double eps = 0.1);

  /**
   * @brief Get parsed road data
   * @return Vector of RoadData structures
   */
  const std::vector<RoadData>& getRoadData() const { return road_data_; }

  /**
   * @brief Get parsed junction data
   * @return Vector of JunctionData structures
   */
  const std::vector<JunctionData>& getJunctionData() const {
    return junction_data_;
  }

  /**
   * @brief Get map bounds
   */
  void getMapBounds(double& min_x, double& max_x, double& min_y,
                    double& max_y) const;

  /**
   * @brief Check if map is loaded
   */
  bool isLoaded() const { return is_loaded_; }

 private:
  void parseRoads(double eps);
  void parseJunctions();
  void calculateBounds();

  std::unique_ptr<odr::OpenDriveMap> odr_map_;
  std::vector<RoadData> road_data_;
  std::vector<JunctionData> junction_data_;

  double min_x_, max_x_, min_y_, max_y_;
  bool is_loaded_;
};

}  // namespace opendrive_parser
