#include "opendrive_parser/opendrive_visualizer.hpp"

#include <algorithm>
#include <iostream>

namespace opendrive_parser {

OpenDriveVisualizer::OpenDriveVisualizer()
    : scale_(1.0),
      offset_x_(0.0),
      offset_y_(0.0),
      draw_width_(0),
      draw_height_(0) {}

cv::Mat OpenDriveVisualizer::generateImage(const OpenDriveParser& parser) {
  // Create image with background color
  cv::Mat image(config_.image_height, config_.image_width, CV_8UC3,
                config_.background_color);

  if (!parser.isLoaded()) {
    std::cerr << "Parser has no loaded data" << std::endl;
    return image;
  }

  // Get map bounds and setup coordinate transformation
  double min_x, max_x, min_y, max_y;
  parser.getMapBounds(min_x, max_x, min_y, max_y);
  setupTransform(min_x, max_x, min_y, max_y);

  const auto& roads = parser.getRoadData();

  // Draw in layers (back to front)

  // 1. Draw reference lines (if enabled)
  if (config_.show_reference_line) {
    drawReferenceLines(image, roads);
  }

  // 2. Draw lane boundaries
  if (config_.show_lane_boundaries) {
    drawLaneBoundaries(image, roads);
  }

  // 3. Draw road marks
  if (config_.show_road_marks) {
    drawRoadMarks(image, roads);
  }

  // 4. Draw legend
  if (config_.show_legend) {
    drawLegend(image);
  }

  return image;
}

bool OpenDriveVisualizer::saveImage(const cv::Mat& image,
                                    const std::string& file_path) {
  try {
    return cv::imwrite(file_path, image);
  } catch (const cv::Exception& e) {
    std::cerr << "OpenCV error saving image: " << e.what() << std::endl;
    return false;
  }
}

void OpenDriveVisualizer::setupTransform(double min_x, double max_x,
                                         double min_y, double max_y) {
  // Calculate drawing area with margins
  int margin_x = static_cast<int>(config_.image_width * config_.margin_ratio);
  int margin_y = static_cast<int>(config_.image_height * config_.margin_ratio);

  draw_width_ = config_.image_width - 2 * margin_x;
  draw_height_ = config_.image_height - 2 * margin_y;

  // Calculate scale to fit map in image (maintain aspect ratio)
  double map_width = max_x - min_x;
  double map_height = max_y - min_y;

  if (map_width <= 0 || map_height <= 0) {
    scale_ = 1.0;
    offset_x_ = config_.image_width / 2.0;
    offset_y_ = config_.image_height / 2.0;
    return;
  }

  double scale_x = draw_width_ / map_width;
  double scale_y = draw_height_ / map_height;
  scale_ = std::min(scale_x, scale_y);

  // Center the map in the image
  double centered_width = map_width * scale_;
  double centered_height = map_height * scale_;

  offset_x_ = margin_x + (draw_width_ - centered_width) / 2.0 - min_x * scale_;
  offset_y_ = margin_y + (draw_height_ - centered_height) / 2.0 +
              max_y * scale_;  // Y is flipped
}

cv::Point OpenDriveVisualizer::worldToImage(double x, double y) const {
  // Convert world coordinates to image coordinates
  // Note: Y is flipped because image Y increases downward
  int img_x = static_cast<int>(x * scale_ + offset_x_);
  int img_y = static_cast<int>(-y * scale_ + offset_y_);
  return cv::Point(img_x, img_y);
}

void OpenDriveVisualizer::drawReferenceLines(
    cv::Mat& image, const std::vector<RoadData>& roads) {
  for (const auto& road : roads) {
    if (road.ref_line_points.size() < 2) continue;

    std::vector<cv::Point> points;
    for (const auto& pt : road.ref_line_points) {
      points.push_back(worldToImage(pt[0], pt[1]));
    }

    cv::polylines(image, points, false, config_.reference_line_color,
                  config_.reference_line_thickness, cv::LINE_AA);
  }
}

void OpenDriveVisualizer::drawLaneBoundaries(
    cv::Mat& image, const std::vector<RoadData>& roads) {
  for (const auto& road : roads) {
    for (const auto& lane : road.lanes) {
      // Draw outer boundary
      if (lane.outer_boundary.size() >= 2) {
        std::vector<cv::Point> points;
        for (const auto& pt : lane.outer_boundary) {
          points.push_back(worldToImage(pt[0], pt[1]));
        }

        cv::polylines(image, points, false, config_.lane_boundary_color,
                      config_.lane_boundary_thickness, cv::LINE_AA);
      }

      // Draw inner boundary (for the center lane, this shows the reference line
      // boundary)
      if (lane.inner_boundary.size() >= 2) {
        std::vector<cv::Point> points;
        for (const auto& pt : lane.inner_boundary) {
          points.push_back(worldToImage(pt[0], pt[1]));
        }

        cv::polylines(image, points, false, config_.lane_boundary_color,
                      config_.lane_boundary_thickness, cv::LINE_AA);
      }
    }
  }
}

void OpenDriveVisualizer::drawRoadMarks(cv::Mat& image,
                                        const std::vector<RoadData>& roads) {
  for (const auto& road : roads) {
    for (const auto& lane : road.lanes) {
      if (lane.road_marks.empty()) continue;

      // Determine color based on road mark color attribute
      cv::Scalar color = config_.road_mark_white_color;
      if (lane.road_mark_color == "yellow") {
        color = config_.road_mark_yellow_color;
      }

      // Draw road marks
      // For broken lines, we draw dashes
      if (lane.road_mark_type == "broken") {
        // Draw dashed line pattern
        for (size_t i = 0; i + 1 < lane.road_marks.size();
             i += 4)  // Skip every other segment for dashed effect
        {
          size_t end_idx = std::min(i + 2, lane.road_marks.size() - 1);

          std::vector<cv::Point> dash_points;
          for (size_t j = i; j <= end_idx; ++j) {
            dash_points.push_back(
                worldToImage(lane.road_marks[j][0], lane.road_marks[j][1]));
          }

          if (dash_points.size() >= 2) {
            cv::polylines(image, dash_points, false, color,
                          config_.road_mark_thickness, cv::LINE_AA);
          }
        }
      } else if (lane.road_mark_type == "solid" ||
                 lane.road_mark_type == "solid_solid") {
        // Draw solid line
        std::vector<cv::Point> points;
        for (const auto& pt : lane.road_marks) {
          points.push_back(worldToImage(pt[0], pt[1]));
        }

        if (points.size() >= 2) {
          cv::polylines(image, points, false, color,
                        config_.road_mark_thickness, cv::LINE_AA);
        }
      } else if (!lane.road_mark_type.empty() &&
                 lane.road_mark_type != "none") {
        // Default: draw as solid line for other types
        std::vector<cv::Point> points;
        for (const auto& pt : lane.road_marks) {
          points.push_back(worldToImage(pt[0], pt[1]));
        }

        if (points.size() >= 2) {
          cv::polylines(image, points, false, color,
                        config_.road_mark_thickness, cv::LINE_AA);
        }
      }
    }
  }
}

void OpenDriveVisualizer::drawLegend(cv::Mat& image) {
  int legend_x = 20;
  int legend_y = 30;
  int line_height = 25;
  int sample_width = 40;
  int text_offset = 55;

  cv::Scalar text_color(255, 255, 255);
  double font_scale = 0.5;
  int font_thickness = 1;

  // Draw title
  cv::putText(image, "Legend:", cv::Point(legend_x, legend_y),
              cv::FONT_HERSHEY_SIMPLEX, font_scale * 1.2, text_color,
              font_thickness + 1);
  legend_y += line_height + 5;

  // Reference line
  if (config_.show_reference_line) {
    cv::line(image, cv::Point(legend_x, legend_y),
             cv::Point(legend_x + sample_width, legend_y),
             config_.reference_line_color, config_.reference_line_thickness);
    cv::putText(image, "Reference Line (Road Center)",
                cv::Point(legend_x + text_offset, legend_y + 5),
                cv::FONT_HERSHEY_SIMPLEX, font_scale, text_color,
                font_thickness);
    legend_y += line_height;
  }

  // Lane boundary
  if (config_.show_lane_boundaries) {
    cv::line(image, cv::Point(legend_x, legend_y),
             cv::Point(legend_x + sample_width, legend_y),
             config_.lane_boundary_color, config_.lane_boundary_thickness);
    cv::putText(
        image, "Lane Boundary", cv::Point(legend_x + text_offset, legend_y + 5),
        cv::FONT_HERSHEY_SIMPLEX, font_scale, text_color, font_thickness);
    legend_y += line_height;
  }

  // Road marks
  if (config_.show_road_marks) {
    // Solid line
    cv::line(image, cv::Point(legend_x, legend_y),
             cv::Point(legend_x + sample_width, legend_y),
             config_.road_mark_white_color, config_.road_mark_thickness);
    cv::putText(image, "Road Mark (Solid)",
                cv::Point(legend_x + text_offset, legend_y + 5),
                cv::FONT_HERSHEY_SIMPLEX, font_scale, text_color,
                font_thickness);
    legend_y += line_height;

    // Dashed line
    for (int i = 0; i < sample_width; i += 10) {
      cv::line(image, cv::Point(legend_x + i, legend_y),
               cv::Point(legend_x + i + 5, legend_y),
               config_.road_mark_white_color, config_.road_mark_thickness);
    }
    cv::putText(image, "Road Mark (Broken/Dashed)",
                cv::Point(legend_x + text_offset, legend_y + 5),
                cv::FONT_HERSHEY_SIMPLEX, font_scale, text_color,
                font_thickness);
    legend_y += line_height;

    // Yellow line
    cv::line(image, cv::Point(legend_x, legend_y),
             cv::Point(legend_x + sample_width, legend_y),
             config_.road_mark_yellow_color, config_.road_mark_thickness);
    cv::putText(image, "Road Mark (Yellow)",
                cv::Point(legend_x + text_offset, legend_y + 5),
                cv::FONT_HERSHEY_SIMPLEX, font_scale, text_color,
                font_thickness);
  }
}

}  // namespace opendrive_parser
