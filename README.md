# Autonomous Harvesting Robot

A HUMAC research prototype for visual navigation and RGB-D tree mapping on a Jetson running ROS 1. The robot detects mock palm trunks, steers toward them, and records their positions.

[Русская версия](README.ru.md) · [Operator dashboard](https://github.com/kemalgeldi/humac-robot-dashboard)

<img src="media/images/robot-prototype.jpg" alt="HUMAC robot and mock palm trunks in the lab" width="500">

## Demonstrations

| Robot navigation | Dashboard and perception |
| --- | --- |
| [![Robot driving between mock trunks](media/images/navigation-preview.jpg)](media/videos/robot-navigation.mp4) | [![Operator dashboard with a camera feed and map](media/images/dashboard-preview.jpg)](media/videos/dashboard-perception.mp4) |
| [Watch the navigation video (75 s)](media/videos/robot-navigation.mp4) | [Watch the dashboard video (63 s)](media/videos/dashboard-perception.mp4) |

![YOLO detections on mock palm trunks](media/images/tree-detection.jpg)

## Features

- Detects mock palm trunks with a custom YOLOv8 model.
- Steers using the target's position in the frame and stops at a bounding-box width threshold.
- Runs a mission state machine with search, approach, dwell, and maneuver states.
- Uses aligned RGB-D frames and TF2 to locate trunks in the `map` frame.
- Stores mapped tree positions with GNSS coordinates in SQLite.
- Publishes RViz markers, an annotated camera feed, and mission telemetry.

## Stack and repository layout

Python, ROS 1, Ultralytics YOLOv8, OpenCV, NumPy, TF2, and SQLite.

```text
visual_servo/
  package.xml                   ROS dependencies
  CMakeLists.txt                Catkin build and node installation
  scripts/unified_mapper.py     Main controller and mapper
experiments/                    Three earlier navigation and mapping revisions
media/                          Photos, previews, and MP4 demos
docs/MEDIA.md                   Media details
requirements-reference.txt      Python dependency reference
```

## ROS topics

| Topic | Message type | Direction and purpose |
| --- | --- | --- |
| `/camera/color/image_raw` | `sensor_msgs/Image` | In · RGB frames |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | In · Aligned 16-bit depth frames |
| `/fix` | `sensor_msgs/NavSatFix` | In · GNSS fixes |
| `/start_mission` | `std_msgs/String` | In · Mission commands |
| `/emergency_stop` | `std_msgs/String` | In · Software stop and release requests |
| `/cmd_vel` | `geometry_msgs/Twist` | Out · Base velocity commands |
| `/yolo/detections` | `vision_msgs/Detection2DArray` | Out · Detection message topic |
| `/harvest_markers` | `visualization_msgs/MarkerArray` | Out · Mapped tree markers |
| `/current_state` | `std_msgs/String` | Out · Mission state label |
| `/trees_done` | `std_msgs/Int32` | Out · Completed dwell count |
| `/fps` | `std_msgs/Float32` | Out · HUD update rate |
| `/gps/fps` | `sensor_msgs/NavSatFix` | Out · GNSS relay |
| `/camera/processed_hud` | `sensor_msgs/Image` | Out · Annotated camera feed |

### State labels

| ID | Label |
| --- | --- |
| 0 | `SEARCH` |
| 1 | `APPROACH` |
| 2 | `HARVEST` |
| 3 | `MANEUVER` |
| 4 | `MANUAL` |
| 5 | `STOPPED` |
| 6 | `PERMISSION` |
| 7 | `PAUSED` |

The node starts in `PERMISSION` and accepts `START`, `PAUSE`, `RESUME`, and `RESET`. The prototype models `HARVEST` as a three-second dwell that increments the counter.

## Quick start

The node targets a Jetson with ROS 1, RGB-D camera topics, and TF2 transforms into `map`. The custom YOLO weights and training dataset are kept outside this repository.

With a compatible Python environment and the ROS dependencies installed, place `visual_servo/` in the catkin workspace's `src/` directory. Provide the weights at `/model_weights/best.pt` and a writable database directory at `/home/jetson/tree_database`.

From the catkin workspace root, with the ROS master running and drive power disabled:

```bash
catkin_make
source devel/setup.bash
rosrun visual_servo unified_mapper.py
```

### Safety boundary

Use one velocity publisher during bench checks. Powered tests require a controller-side command timeout and an independent physical emergency stop.

## Source checks

GitHub Actions checks Python syntax, ROS package XML, and local documentation links.

```bash
python3 -m compileall -q visual_servo/scripts experiments
python3 -c "import xml.etree.ElementTree as ET; ET.parse('visual_servo/package.xml')"
```
