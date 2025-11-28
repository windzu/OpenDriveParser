# OpenDriveParser

A ROS2 node for parsing and visualizing OpenDRIVE (.xodr) map files.

[中文](#中文说明) | [English](#english)

---

## English

### Overview

OpenDriveParser is a ROS2 package that parses OpenDRIVE format road network files and provides:

- **2D Visualization**: Generate bird's-eye view images of the road network
- **ROS2 Markers**: Publish visualization markers for RViz display
- **Configurable Output**: Control what elements to visualize through parameters

### Visualization Results

#### 2D Image Output
![OpenDRIVE Map Visualization](image/default.png)

#### RViz Visualization
![OpenDRIVE RViz Visualization](image/default_rviz.png)

### Dependencies

- ROS2 Humble
- OpenCV
- libOpenDRIVE (included in `third_party/`)

### Build

```bash
cd /workspace
colcon build --packages-select opendrive_parser
source install/setup.bash
```

### Usage

#### Basic Usage

```bash
# Launch with default settings
ros2 launch opendrive_parser opendrive_parser.launch.py
```

#### Custom OpenDRIVE File

```bash
ros2 launch opendrive_parser opendrive_parser.launch.py \
    xodr_file:=/path/to/your/map.xodr
```

#### Configure Output

```bash
ros2 launch opendrive_parser opendrive_parser.launch.py \
    xodr_file:=/path/to/map.xodr \
    output_image_path:=/home/user/map.png \
    save_image:=true \
    publish_markers:=true
```

### Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `xodr_file` | `data/default.xodr` | Path to OpenDRIVE file |
| `output_image_path` | `/tmp/opendrive_map.png` | Output image path |
| `save_image` | `true` | Whether to save visualization image |
| `publish_markers` | `true` | Whether to publish ROS markers |
| `frame_id` | `map` | Frame ID for markers |
| `show_reference_line` | `false` | Show road reference lines |
| `show_lane_boundaries` | `true` | Show lane boundaries |
| `show_road_marks` | `true` | Show road markings (dashed/solid lines) |
| `show_legend` | `true` | Show legend in image |
| `image_width` | `1920` | Output image width |
| `image_height` | `1080` | Output image height |
| `line_resolution` | `0.5` | Line sampling resolution (smaller = smoother) |
| `publish_rate` | `1.0` | Marker publish rate (Hz) |

### ROS Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/opendrive_markers` | `visualization_msgs/MarkerArray` | Road network visualization markers |

### Visualization Elements

| Element | Color | Description |
|---------|-------|-------------|
| Lane Boundary | White | Boundaries between lanes |
| Road Mark (Solid) | White | Solid lane markings |
| Road Mark (Broken) | White | Dashed lane markings |
| Road Mark (Yellow) | Yellow | Yellow lane markings |
| Reference Line | Gray | Road center reference line (optional) |

### Project Structure

```
OpenDriveParser/
├── CMakeLists.txt
├── package.xml
├── README.md
├── include/opendrive_parser/
│   ├── opendrive_parser.hpp
│   ├── opendrive_visualizer.hpp
│   └── marker_publisher.hpp
├── src/
│   ├── opendrive_parser_node.cpp
│   ├── opendrive_visualizer.cpp
│   └── marker_publisher.cpp
├── launch/
│   └── opendrive_parser.launch.py
├── data/
│   └── default.xodr
├── image/
│   ├── default_opendrive_map.png
│   └── default_opendrive_map_rviz.png
└── third_party/
    └── libOpenDRIVE/
```

---

## 中文说明

### 概述

OpenDriveParser 是一个用于解析和可视化 OpenDRIVE (.xodr) 地图文件的 ROS2 功能包，提供：

- **2D 可视化**：生成道路网络的鸟瞰图
- **ROS2 Markers**：发布可视化标记供 RViz 显示
- **可配置输出**：通过参数控制可视化内容

### 可视化效果

#### 2D 图片输出
![OpenDRIVE 地图可视化](image/default_opendrive_map.png)

#### RViz 可视化
![OpenDRIVE RViz 可视化](image/default_opendrive_map_rviz.png)

### 依赖

- ROS2 Humble
- OpenCV
- libOpenDRIVE（包含在 `third_party/` 目录中）

### 编译

```bash
cd /workspace
colcon build --packages-select opendrive_parser
source install/setup.bash
```

### 使用方法

#### 基本使用

```bash
# 使用默认配置启动
ros2 launch opendrive_parser opendrive_parser.launch.py
```

#### 自定义 OpenDRIVE 文件

```bash
ros2 launch opendrive_parser opendrive_parser.launch.py \
    xodr_file:=/path/to/your/map.xodr
```

#### 配置输出

```bash
ros2 launch opendrive_parser opendrive_parser.launch.py \
    xodr_file:=/path/to/map.xodr \
    output_image_path:=/home/user/map.png \
    save_image:=true \
    publish_markers:=true
```

### 参数说明

| 参数 | 默认值 | 说明 |
|-----|--------|------|
| `xodr_file` | `data/default.xodr` | OpenDRIVE 文件路径 |
| `output_image_path` | `/tmp/opendrive_map.png` | 输出图片路径 |
| `save_image` | `true` | 是否保存可视化图片 |
| `publish_markers` | `true` | 是否发布 ROS markers |
| `frame_id` | `map` | Marker 的坐标系 |
| `show_reference_line` | `false` | 显示道路参考线 |
| `show_lane_boundaries` | `true` | 显示车道边界线 |
| `show_road_marks` | `true` | 显示车道标记线（虚线/实线） |
| `show_legend` | `true` | 在图片中显示图例 |
| `image_width` | `1920` | 输出图片宽度 |
| `image_height` | `1080` | 输出图片高度 |
| `line_resolution` | `0.5` | 线条采样分辨率（越小越平滑） |
| `publish_rate` | `1.0` | Marker 发布频率 (Hz) |

### ROS 话题

| 话题 | 类型 | 说明 |
|-----|------|------|
| `/opendrive_markers` | `visualization_msgs/MarkerArray` | 道路网络可视化标记 |

### 可视化元素说明

| 元素 | 颜色 | 说明 |
|-----|------|------|
| 车道边界 | 白色 | 车道之间的边界线 |
| 车道标记（实线） | 白色 | 实线车道标记 |
| 车道标记（虚线） | 白色 | 虚线车道标记 |
| 车道标记（黄线） | 黄色 | 黄色车道标记 |
| 参考线 | 灰色 | 道路中心参考线（可选） |

### 项目结构

```
OpenDriveParser/
├── CMakeLists.txt
├── package.xml
├── README.md
├── include/opendrive_parser/
│   ├── opendrive_parser.hpp
│   ├── opendrive_visualizer.hpp
│   └── marker_publisher.hpp
├── src/
│   ├── opendrive_parser_node.cpp
│   ├── opendrive_visualizer.cpp
│   └── marker_publisher.cpp
├── launch/
│   └── opendrive_parser.launch.py
├── data/
│   └── default.xodr
├── image/
│   ├── default_opendrive_map.png
│   └── default_opendrive_map_rviz.png
└── third_party/
    └── libOpenDRIVE/
```

---

## License

MIT License