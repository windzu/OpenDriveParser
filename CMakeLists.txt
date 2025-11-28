cmake_minimum_required(VERSION 3.8)
project(opendrive_parser)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# Build libOpenDRIVE as a subdirectory
add_subdirectory(third_party/libOpenDRIVE)

# Include directories
include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/libOpenDRIVE/include
)

# Add executable
add_executable(opendrive_parser_node
  src/opendrive_parser_node.cpp
  src/opendrive_visualizer.cpp
  src/marker_publisher.cpp
)

# Link libraries
target_link_libraries(opendrive_parser_node
  OpenDrive
  ${OpenCV_LIBS}
)

ament_target_dependencies(opendrive_parser_node
  rclcpp
  std_msgs
  visualization_msgs
  geometry_msgs
)

# Install targets
install(TARGETS
  opendrive_parser_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# Install data files
install(DIRECTORY
  data
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
