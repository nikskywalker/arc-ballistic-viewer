# Ballistic Viewer Node

A ROS2 visual debugging node developed during my contribution to **RoboTO**, the robotics team from Politecnico di Torino competing in the **ARC (Advanced Robotics Competition)**.

The node sits between the perception layer and the tactical layer of the autonomous vision pipeline, providing real-time visual feedback for human supervision via RViz. It does not issue any control commands — its sole purpose is to make the internal state of the pipeline observable and inspectable.

---

## Context

In the ARC pipeline, two upstream nodes feed this debugger:

- A **YOLOv8-based detection node** that identifies robot armor plates in the camera feed and enriches each bounding box with 3D depth data from an Intel RealSense sensor (`/detections_output/with_pose`).
- A **strategy/filter node** that scores all active detections and selects the single optimal engagement target based on distance, centering, and bounding box geometry (`/detections_output/optimal_target`).

This node consumes both streams — along with the raw camera feed — and renders three independent visualization channels that can be monitored simultaneously in RViz.

---

## Output Channels

### `/yolov8_processed/all` — All Detections

Renders every detection produced by the YOLO model in a single frame. Useful for verifying baseline detection accuracy and spotting missed or spurious detections.

<img src="media/All_detections_available.png" width="600"/>

---

### `/yolov8_processed/optimal` — Optimal Target

Highlights only the target selected by the strategy node. Displays class label, confidence score, and 3D coordinates (x, y, z) to validate the selection logic. This channel carries the full target metadata — more information than the ballistics channel, where the same detection is used only as input to the aiming calculation.

<img src="media/Optimal_Target.png" width="600"/>

---

### `/yolov8_processed/ballistics` — Ballistic Correction

The core output of this node. Overlays a real-time ballistic correction on the optimal target:

- 🔴 **Red dot** — center of the target bounding box (where the projectile must land)
- 🟡 **Yellow dot** — corrected gimbal aim point (where to point to actually hit the target)
- **DROP / Dist label** — pixel correction amount and target depth in meters

The yellow dot is always above the red dot. The vertical offset compensates for gravitational bullet drop: the gimbal must aim higher than the target so the projectile's parabolic trajectory brings it onto the armor plate.

<img src="media/OptTarget_Ballistic.png" width="600"/>

<img src="media/Gif_ballistic_viewer_node.gif" width="600"/>

---

## Ballistic Model

The gravity drop is computed from the target depth using standard projectile kinematics and pinhole camera projection:

```
t       = Z / v               # time of flight [s]
drop_m  = 0.5 · g · t²       # vertical drop in meters
drop_px = drop_m · fy / Z    # projected onto image plane [px]
```

Where `Z` is the depth from the RealSense pointcloud, `v` is the muzzle velocity, `g` is gravitational acceleration, and `fy` is the camera focal length (currently a static parameter — see TODO in code).

---

## ROS2 Interface

### Subscriptions

| Topic | Type | Description |
|:---|:---|:---|
| `/image` | `sensor_msgs/Image` | Raw camera feed |
| `/detections_output/with_pose` | `vision_msgs/Detection2DArray` | YOLO detections with 3D pose |
| `/detections_output/optimal_target` | `vision_msgs/Detection2D` | Target selected by strategy node |

All three topics are synchronized with `ApproximateTimeSynchronizer` (slop: 100ms) to handle small timestamp differences introduced by processing latency.

### Publications

| Topic | Type | Description |
|:---|:---|:---|
| `/yolov8_processed/all` | `sensor_msgs/Image` | All detections (green) |
| `/yolov8_processed/optimal` | `sensor_msgs/Image` | Optimal target only (red) |
| `/yolov8_processed/ballistics` | `sensor_msgs/Image` | Ballistic correction overlay |

---

## Parameters

All physical and optical constants are exposed as ROS2 parameters for runtime tuning without recompilation.

| Parameter | Default | Description |
|:---|:---|:---|
| `bullet_speed` | `12.0` | Muzzle velocity [m/s] |
| `gravity` | `9.81` | Gravitational acceleration [m/s²] |
| `pixel_scale_factor` | `800.0` | Proxy for camera focal length `fy` [px] |
| `yolo_width` | `640.0` | YOLO inference width [px] |
| `yolo_height` | `480.0` | YOLO inference height [px] |
| `x_offset` | `0.0` | Camera-to-firing-axis offset X [px] |
| `y_offset` | `0.0` | Camera-to-firing-axis offset Y [px] |

> **Note:** `x_offset` and `y_offset` are hardware calibration values for correcting the mechanical displacement between the camera optical center and the firing axis. Set to `0.0` for rosbag replay; tune on physical hardware.

---

## Usage

### Run on live hardware

```bash
ros2 run arc_debugger viewer --ros-args -p bullet_speed:=12.0 -p pixel_scale_factor:=800.0
```

### Replay from rosbag

```bash
# Terminal 1 — strategy/filter node
ros2 run arc_debugger filter

# Terminal 2 — ballistic viewer
ros2 run arc_debugger viewer --ros-args -p x_offset:=0.0 -p y_offset:=0.0

# Terminal 3 — rosbag (remap topic name if needed)
ros2 bag play <your_bag> --remap /output_detections_with_pose:=/detections_output/with_pose
```

Then open RViz and add an `Image` display for each of the three output topics.

---

## Dependencies

- ROS2 Jazzy (Ubuntu 24.04) or ROS2 Humble (Ubuntu 22.04)
- `rclpy`
- `sensor_msgs`, `vision_msgs`, `nav_msgs`, `geometry_msgs`
- `cv_bridge`, `message_filters`
- `opencv-python`

---

## Credits

`bbox_filter_node_plus_shooting.py` and `score_functions.py` are part of the **RoboTO** team codebase and were developed by other team members. The original source is available at [Team-RoboTO/CV_AI-Navigation](https://github.com/Team-RoboTO/CV_AI-Navigation).

`ballistic_viewer_node.py` was developed by me as a personal contribution to the pipeline during my time with the team.