#pragma once

#include <opencv2/opencv.hpp>
#include <string>

#include "opendrive_parser/opendrive_parser.hpp"

namespace opendrive_parser {

/**
 * @brief Configuration for visualization
 */
struct VisualizationConfig {
  // Image settings
  int image_width = 1920;
  int image_height = 1080;
  double margin_ratio = 0.1;  // Margin as ratio of image size

  // What to visualize
  bool show_reference_line = true;
  bool show_lane_boundaries = true;
  bool show_road_marks = true;
  bool show_legend = true;

  // Colors (BGR format for OpenCV)
  cv::Scalar background_color = cv::Scalar(40, 40, 40);         // Dark gray
  cv::Scalar reference_line_color = cv::Scalar(128, 128, 128);  // Gray
  cv::Scalar driving_lane_color =
      cv::Scalar(200, 200, 200);  // Light gray (road surface)
  cv::Scalar lane_boundary_color = cv::Scalar(255, 255, 255);    // White
  cv::Scalar road_mark_white_color = cv::Scalar(255, 255, 255);  // White
  cv::Scalar road_mark_yellow_color = cv::Scalar(0, 255, 255);   // Yellow
  cv::Scalar junction_color = cv::Scalar(100, 150, 100);         // Green-ish

  // Line thickness
  int reference_line_thickness = 1;
  int lane_boundary_thickness = 2;
  int road_mark_thickness = 2;
};

/**
 * @brief Class to visualize OpenDRIVE data as 2D images
 */
class OpenDriveVisualizer {
 public:
  OpenDriveVisualizer();
  ~OpenDriveVisualizer() = default;

  /**
   * @brief Set visualization configuration
   */
  void setConfig(const VisualizationConfig& config) { config_ = config; }

  /**
   * @brief Get current configuration
   */
  VisualizationConfig& getConfig() { return config_; }

  /**
   * @brief Generate visualization image from parsed data
   * @param parser The OpenDrive parser with loaded data
   * @return Generated image
   */
  cv::Mat generateImage(const OpenDriveParser& parser);

  /**
   * @brief Save image to file
   * @param image The image to save
   * @param file_path Output file path
   * @return true if save successful
   */
  bool saveImage(const cv::Mat& image, const std::string& file_path);

 private:
  /**
   * @brief Convert world coordinates to image coordinates
   */
  cv::Point worldToImage(double x, double y) const;

  /**
   * @brief Draw reference lines
   */
  void drawReferenceLines(cv::Mat& image, const std::vector<RoadData>& roads);

  /**
   * @brief Draw lane boundaries
   */
  void drawLaneBoundaries(cv::Mat& image, const std::vector<RoadData>& roads);

  /**
   * @brief Draw road marks (lane markings)
   */
  void drawRoadMarks(cv::Mat& image, const std::vector<RoadData>& roads);

  /**
   * @brief Draw legend explaining colors
   */
  void drawLegend(cv::Mat& image);

  /**
   * @brief Setup coordinate transformation
   */
  void setupTransform(double min_x, double max_x, double min_y, double max_y);

  VisualizationConfig config_;

  // Coordinate transformation parameters
  double scale_;
  double offset_x_;
  double offset_y_;
  int draw_width_;
  int draw_height_;
};

}  // namespace opendrive_parser
