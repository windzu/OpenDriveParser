#include "opendrive_parser/marker_publisher.hpp"

namespace opendrive_parser {

MarkerPublisher::MarkerPublisher(rclcpp::Node* node) : node_(node) {
  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
      "opendrive_markers", 10);
}

void MarkerPublisher::publish(const OpenDriveParser& parser) {
  if (!parser.isLoaded()) {
    return;
  }

  visualization_msgs::msg::MarkerArray markers;
  int marker_id = 0;

  const auto& roads = parser.getRoadData();

  // First, add a delete all marker to clear previous markers
  visualization_msgs::msg::Marker delete_marker;
  delete_marker.header.frame_id = config_.frame_id;
  delete_marker.header.stamp = node_->now();
  delete_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  markers.markers.push_back(delete_marker);

  if (config_.publish_reference_lines) {
    createReferenceLineMarkers(markers, roads, marker_id);
  }

  if (config_.publish_lane_boundaries) {
    createLaneBoundaryMarkers(markers, roads, marker_id);
  }

  if (config_.publish_road_marks) {
    createRoadMarkMarkers(markers, roads, marker_id);
  }

  marker_pub_->publish(markers);
}

void MarkerPublisher::createReferenceLineMarkers(
    visualization_msgs::msg::MarkerArray& markers,
    const std::vector<RoadData>& roads, int& marker_id) {
  for (const auto& road : roads) {
    if (road.ref_line_points.size() < 2) continue;

    auto marker = createLineStripMarker(
        marker_id++, "reference_lines", road.ref_line_points,
        config_.reference_line_z, config_.reference_line_width, 0.5f, 0.5f,
        0.5f, 1.0f  // Gray
    );

    markers.markers.push_back(marker);
  }
}

void MarkerPublisher::createLaneBoundaryMarkers(
    visualization_msgs::msg::MarkerArray& markers,
    const std::vector<RoadData>& roads, int& marker_id) {
  for (const auto& road : roads) {
    for (const auto& lane : road.lanes) {
      // Outer boundary
      if (lane.outer_boundary.size() >= 2) {
        auto marker = createLineStripMarker(
            marker_id++, "lane_boundaries", lane.outer_boundary,
            config_.lane_boundary_z, config_.lane_boundary_width, 1.0f, 1.0f,
            1.0f, 1.0f  // White
        );
        markers.markers.push_back(marker);
      }

      // Inner boundary
      if (lane.inner_boundary.size() >= 2) {
        auto marker = createLineStripMarker(
            marker_id++, "lane_boundaries", lane.inner_boundary,
            config_.lane_boundary_z, config_.lane_boundary_width, 1.0f, 1.0f,
            1.0f, 1.0f  // White
        );
        markers.markers.push_back(marker);
      }
    }
  }
}

void MarkerPublisher::createRoadMarkMarkers(
    visualization_msgs::msg::MarkerArray& markers,
    const std::vector<RoadData>& roads, int& marker_id) {
  for (const auto& road : roads) {
    for (const auto& lane : road.lanes) {
      if (lane.road_marks.empty()) continue;
      if (lane.road_mark_type == "none") continue;

      // Determine color
      float r = 1.0f, g = 1.0f, b = 1.0f;  // Default white
      if (lane.road_mark_color == "yellow") {
        r = 1.0f;
        g = 1.0f;
        b = 0.0f;
      }

      auto marker = createLineStripMarker(
          marker_id++, "road_marks", lane.road_marks, config_.road_mark_z,
          config_.road_mark_width, r, g, b, 1.0f);

      markers.markers.push_back(marker);
    }
  }
}

visualization_msgs::msg::Marker MarkerPublisher::createLineStripMarker(
    int id, const std::string& ns,
    const std::vector<std::array<double, 3>>& points, double z_offset,
    double width, float r, float g, float b, float a) {
  visualization_msgs::msg::Marker marker;

  marker.header.frame_id = config_.frame_id;
  marker.header.stamp = node_->now();
  marker.ns = ns;
  marker.id = id;
  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;

  marker.pose.orientation.w = 1.0;

  marker.scale.x = width;  // Line width

  marker.color.r = r;
  marker.color.g = g;
  marker.color.b = b;
  marker.color.a = a;

  marker.lifetime = rclcpp::Duration(0, 0);  // Never expire

  for (const auto& pt : points) {
    geometry_msgs::msg::Point p;
    p.x = pt[0];
    p.y = pt[1];
    p.z = pt[2] + z_offset;
    marker.points.push_back(p);
  }

  return marker;
}

}  // namespace opendrive_parser
