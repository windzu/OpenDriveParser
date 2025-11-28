import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Get package share directory
    pkg_share = get_package_share_directory("opendrive_parser")

    # Default xodr file path
    default_xodr_file = os.path.join(pkg_share, "data", "default.xodr")

    # Declare launch arguments
    xodr_file_arg = DeclareLaunchArgument(
        "xodr_file",
        default_value=default_xodr_file,
        description="Path to the OpenDRIVE (.xodr) file",
    )

    output_image_path_arg = DeclareLaunchArgument(
        "output_image_path",
        default_value="/tmp/opendrive_map.png",
        description="Path to save the visualization image",
    )

    save_image_arg = DeclareLaunchArgument(
        "save_image",
        default_value="true",
        description="Whether to save visualization image",
    )

    publish_markers_arg = DeclareLaunchArgument(
        "publish_markers",
        default_value="true",
        description="Whether to publish ROS markers for RViz",
    )

    frame_id_arg = DeclareLaunchArgument(
        "frame_id", default_value="map", description="Frame ID for published markers"
    )

    # Image visualization options
    show_reference_line_arg = DeclareLaunchArgument(
        "show_reference_line",
        default_value="false",
        description="Show road reference lines in visualization",
    )

    show_lane_boundaries_arg = DeclareLaunchArgument(
        "show_lane_boundaries",
        default_value="true",
        description="Show lane boundaries in visualization",
    )

    show_road_marks_arg = DeclareLaunchArgument(
        "show_road_marks",
        default_value="true",
        description="Show road marks/lane markings in visualization",
    )

    show_legend_arg = DeclareLaunchArgument(
        "show_legend",
        default_value="true",
        description="Show legend in visualization image",
    )

    # Image size
    image_width_arg = DeclareLaunchArgument(
        "image_width",
        default_value="1920",
        description="Width of output visualization image",
    )

    image_height_arg = DeclareLaunchArgument(
        "image_height",
        default_value="1080",
        description="Height of output visualization image",
    )

    # Parsing resolution
    line_resolution_arg = DeclareLaunchArgument(
        "line_resolution",
        default_value="0.5",
        description="Resolution for line sampling (smaller = more points, smoother lines)",
    )

    # Marker publishing rate
    publish_rate_arg = DeclareLaunchArgument(
        "publish_rate",
        default_value="1.0",
        description="Rate (Hz) for publishing markers",
    )

    # Create node
    opendrive_parser_node = Node(
        package="opendrive_parser",
        executable="opendrive_parser_node",
        name="opendrive_parser_node",
        output="screen",
        parameters=[
            {
                "xodr_file": LaunchConfiguration("xodr_file"),
                "output_image_path": LaunchConfiguration("output_image_path"),
                "save_image": LaunchConfiguration("save_image"),
                "publish_markers": LaunchConfiguration("publish_markers"),
                "frame_id": LaunchConfiguration("frame_id"),
                "show_reference_line": LaunchConfiguration("show_reference_line"),
                "show_lane_boundaries": LaunchConfiguration("show_lane_boundaries"),
                "show_road_marks": LaunchConfiguration("show_road_marks"),
                "show_legend": LaunchConfiguration("show_legend"),
                "image_width": LaunchConfiguration("image_width"),
                "image_height": LaunchConfiguration("image_height"),
                "line_resolution": LaunchConfiguration("line_resolution"),
                "publish_rate": LaunchConfiguration("publish_rate"),
                # Marker publishing options (same as image options by default)
                "publish_reference_lines": LaunchConfiguration("show_reference_line"),
                "publish_lane_boundaries": LaunchConfiguration("show_lane_boundaries"),
                "publish_road_marks": LaunchConfiguration("show_road_marks"),
            }
        ],
    )

    return LaunchDescription(
        [
            xodr_file_arg,
            output_image_path_arg,
            save_image_arg,
            publish_markers_arg,
            frame_id_arg,
            show_reference_line_arg,
            show_lane_boundaries_arg,
            show_road_marks_arg,
            show_legend_arg,
            image_width_arg,
            image_height_arg,
            line_resolution_arg,
            publish_rate_arg,
            opendrive_parser_node,
        ]
    )
