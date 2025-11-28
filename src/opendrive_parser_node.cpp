#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <rclcpp/rclcpp.hpp>

#include "opendrive_parser/marker_publisher.hpp"
#include "opendrive_parser/opendrive_parser.hpp"
#include "opendrive_parser/opendrive_visualizer.hpp"

namespace opendrive_parser {

class OpenDriveParserNode : public rclcpp::Node {
 public:
  OpenDriveParserNode() : Node("opendrive_parser_node") {
    // Declare parameters
    declareParameters();

    // Initialize components
    parser_ = std::make_unique<OpenDriveParser>();
    visualizer_ = std::make_unique<OpenDriveVisualizer>();
    marker_publisher_ = std::make_unique<MarkerPublisher>(this);

    // Configure visualization
    configureVisualization();

    // Load and parse the map
    if (loadMap()) {
      // Generate and save image if enabled
      if (get_parameter("save_image").as_bool()) {
        generateAndSaveImage();
      }

      // Publish markers if enabled
      if (get_parameter("publish_markers").as_bool()) {
        // Create a timer for periodic publishing
        marker_timer_ = create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(
                1000.0 / get_parameter("publish_rate").as_double())),
            std::bind(&OpenDriveParserNode::publishMarkers, this));

        RCLCPP_INFO(get_logger(), "Started marker publishing at %.1f Hz",
                    get_parameter("publish_rate").as_double());
      }
    }
  }

 private:
  void declareParameters() {
    // File paths
    declare_parameter<std::string>("xodr_file", "");
    declare_parameter<std::string>("output_image_path",
                                   "/tmp/opendrive_map.png");

    // Image settings
    declare_parameter<int>("image_width", 1920);
    declare_parameter<int>("image_height", 1080);

    // Visualization options
    declare_parameter<bool>("save_image", true);
    declare_parameter<bool>("show_reference_line", false);
    declare_parameter<bool>("show_lane_boundaries", true);
    declare_parameter<bool>("show_road_marks", true);
    declare_parameter<bool>("show_legend", true);

    // Marker publishing options
    declare_parameter<bool>("publish_markers", true);
    declare_parameter<double>("publish_rate", 1.0);
    declare_parameter<std::string>("frame_id", "map");
    declare_parameter<bool>("publish_reference_lines", false);
    declare_parameter<bool>("publish_lane_boundaries", true);
    declare_parameter<bool>("publish_road_marks", true);

    // Parsing options
    declare_parameter<double>("line_resolution",
                              0.5);  // Epsilon for line approximation
  }

  void configureVisualization() {
    // Configure image visualizer
    auto& vis_config = visualizer_->getConfig();
    vis_config.image_width = get_parameter("image_width").as_int();
    vis_config.image_height = get_parameter("image_height").as_int();
    vis_config.show_reference_line =
        get_parameter("show_reference_line").as_bool();
    vis_config.show_lane_boundaries =
        get_parameter("show_lane_boundaries").as_bool();
    vis_config.show_road_marks = get_parameter("show_road_marks").as_bool();
    vis_config.show_legend = get_parameter("show_legend").as_bool();

    // Configure marker publisher
    auto& marker_config = marker_publisher_->getConfig();
    marker_config.frame_id = get_parameter("frame_id").as_string();
    marker_config.publish_reference_lines =
        get_parameter("publish_reference_lines").as_bool();
    marker_config.publish_lane_boundaries =
        get_parameter("publish_lane_boundaries").as_bool();
    marker_config.publish_road_marks =
        get_parameter("publish_road_marks").as_bool();
  }

  bool loadMap() {
    std::string xodr_file = get_parameter("xodr_file").as_string();

    // If no file specified, try to use default
    if (xodr_file.empty()) {
      try {
        std::string package_share =
            ament_index_cpp::get_package_share_directory("opendrive_parser");
        xodr_file = package_share + "/data/default.xodr";
      } catch (const std::exception& e) {
        // Fallback to source directory for development
        xodr_file = "/workspace/src/OpenDriveParser/data/default.xodr";
      }
    }

    RCLCPP_INFO(get_logger(), "Loading OpenDRIVE file: %s", xodr_file.c_str());

    if (!std::filesystem::exists(xodr_file)) {
      RCLCPP_ERROR(get_logger(), "OpenDRIVE file not found: %s",
                   xodr_file.c_str());
      return false;
    }

    double eps = get_parameter("line_resolution").as_double();
    if (parser_->loadFile(xodr_file, eps)) {
      RCLCPP_INFO(get_logger(), "Successfully loaded OpenDRIVE file");
      RCLCPP_INFO(get_logger(), "Parsed %zu roads",
                  parser_->getRoadData().size());

      double min_x, max_x, min_y, max_y;
      parser_->getMapBounds(min_x, max_x, min_y, max_y);
      RCLCPP_INFO(get_logger(), "Map bounds: X[%.2f, %.2f], Y[%.2f, %.2f]",
                  min_x, max_x, min_y, max_y);
      return true;
    } else {
      RCLCPP_ERROR(get_logger(), "Failed to parse OpenDRIVE file");
      return false;
    }
  }

  void generateAndSaveImage() {
    RCLCPP_INFO(get_logger(), "Generating visualization image...");

    cv::Mat image = visualizer_->generateImage(*parser_);

    std::string output_path = get_parameter("output_image_path").as_string();

    // Ensure output directory exists
    std::filesystem::path p(output_path);
    if (p.has_parent_path()) {
      std::filesystem::create_directories(p.parent_path());
    }

    if (visualizer_->saveImage(image, output_path)) {
      RCLCPP_INFO(get_logger(), "Saved visualization image to: %s",
                  output_path.c_str());
    } else {
      RCLCPP_ERROR(get_logger(), "Failed to save visualization image");
    }
  }

  void publishMarkers() {
    if (parser_->isLoaded()) {
      marker_publisher_->publish(*parser_);
    }
  }

  std::unique_ptr<OpenDriveParser> parser_;
  std::unique_ptr<OpenDriveVisualizer> visualizer_;
  std::unique_ptr<MarkerPublisher> marker_publisher_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
};

}  // namespace opendrive_parser

// OpenDriveParser implementation
namespace opendrive_parser {

OpenDriveParser::OpenDriveParser()
    : min_x_(0), max_x_(0), min_y_(0), max_y_(0), is_loaded_(false) {}

bool OpenDriveParser::loadFile(const std::string& file_path, double eps) {
  try {
    odr_map_ = std::make_unique<odr::OpenDriveMap>(file_path);
    parseRoads(eps);
    parseJunctions();
    calculateBounds();
    is_loaded_ = true;
    return true;
  } catch (const std::exception& e) {
    std::cerr << "Error loading OpenDRIVE file: " << e.what() << std::endl;
    is_loaded_ = false;
    return false;
  }
}

void OpenDriveParser::parseRoads(double eps) {
  road_data_.clear();

  for (const auto& road : odr_map_->get_roads()) {
    RoadData road_data;
    road_data.road_id = road.id;
    road_data.road_name = road.name;
    road_data.length = road.length;

    // Sample reference line
    for (double s = 0; s <= road.length; s += eps) {
      odr::Vec3D pt = road.get_xyz(s, 0.0, 0.0);
      road_data.ref_line_points.push_back({pt[0], pt[1], pt[2]});
    }
    // Add endpoint
    odr::Vec3D end_pt = road.get_xyz(road.length, 0.0, 0.0);
    road_data.ref_line_points.push_back({end_pt[0], end_pt[1], end_pt[2]});

    // Parse lane sections
    for (const auto& lanesection : road.get_lanesections()) {
      double section_start = lanesection.s0;
      double section_end = road.get_lanesection_end(lanesection);

      // Get all lanes (left, center, right)
      auto all_lanes = lanesection.get_lanes();

      for (const auto& lane : all_lanes) {
        // Skip center lane (id=0)
        if (lane.id == 0) continue;

        RoadData::LaneData lane_data;
        lane_data.lane_id = lane.id;
        lane_data.lane_type = lane.type;

        // Get lane border lines
        try {
          // Inner boundary
          odr::Line3D inner_line = road.get_lane_border_line(
              lane, section_start, section_end, eps, false);
          for (const auto& pt : inner_line) {
            lane_data.inner_boundary.push_back({pt[0], pt[1], pt[2]});
          }

          // Outer boundary
          odr::Line3D outer_line = road.get_lane_border_line(
              lane, section_start, section_end, eps, true);
          for (const auto& pt : outer_line) {
            lane_data.outer_boundary.push_back({pt[0], pt[1], pt[2]});
          }

          // Get road marks
          auto roadmarks = lane.get_roadmarks(section_start, section_end);
          if (!roadmarks.empty()) {
            lane_data.road_mark_type = roadmarks[0].type;

            // Sample road mark positions along outer boundary
            for (const auto& rm : roadmarks) {
              for (double s = rm.s_start; s <= rm.s_end; s += eps) {
                // Road marks are at the outer edge of the lane
                odr::Vec3D pt = road.get_xyz(s, rm.t_offset, 0.0);
                lane_data.road_marks.push_back({pt[0], pt[1], pt[2]});
              }
            }
          }
        } catch (const std::exception& e) {
          // Some lanes might not have valid geometry
          continue;
        }

        road_data.lanes.push_back(lane_data);
      }
    }

    road_data_.push_back(road_data);
  }
}

void OpenDriveParser::parseJunctions() {
  junction_data_.clear();

  for (const auto& junction : odr_map_->get_junctions()) {
    JunctionData jd;
    jd.junction_id = junction.id;
    jd.junction_name = junction.name;

    for (const auto& [id, connection] : junction.id_to_connection) {
      jd.connecting_roads.push_back(connection.connecting_road);
    }

    junction_data_.push_back(jd);
  }
}

void OpenDriveParser::calculateBounds() {
  if (road_data_.empty()) return;

  min_x_ = std::numeric_limits<double>::max();
  max_x_ = std::numeric_limits<double>::lowest();
  min_y_ = std::numeric_limits<double>::max();
  max_y_ = std::numeric_limits<double>::lowest();

  for (const auto& road : road_data_) {
    // Check reference line points
    for (const auto& pt : road.ref_line_points) {
      min_x_ = std::min(min_x_, pt[0]);
      max_x_ = std::max(max_x_, pt[0]);
      min_y_ = std::min(min_y_, pt[1]);
      max_y_ = std::max(max_y_, pt[1]);
    }

    // Check lane boundaries
    for (const auto& lane : road.lanes) {
      for (const auto& pt : lane.outer_boundary) {
        min_x_ = std::min(min_x_, pt[0]);
        max_x_ = std::max(max_x_, pt[0]);
        min_y_ = std::min(min_y_, pt[1]);
        max_y_ = std::max(max_y_, pt[1]);
      }
    }
  }
}

void OpenDriveParser::getMapBounds(double& min_x, double& max_x, double& min_y,
                                   double& max_y) const {
  min_x = min_x_;
  max_x = max_x_;
  min_y = min_y_;
  max_y = max_y_;
}

}  // namespace opendrive_parser

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<opendrive_parser::OpenDriveParserNode>();

  rclcpp::spin(node);
  rclcpp::shutdown();

  return 0;
}
