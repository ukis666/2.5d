# Architecture

This repository implements a ROS 2 Jazzy validation harness and buildable
vertical slices for the documented semantic 2.5D chain:

```text
S_2.5D =
SpatialMemory(
  CameraLiDARSectorFuse(
    Det(I),
    DF-SLAM_2D(YawDeskew_IMU(L)),
    U
  )
)
```

The current default is pre-SLAM simulation. Gazebo odometry/TF and a temporary
identity `map -> odom` transform are used only to keep the simulation and RViz
flow runnable until the real LiDAR-IMU SLAM slice owns localization.

The architecture is simulation-first and provenance-aware. A result must state
whether it used pre-SLAM Gazebo pose, the `lidar_imu` SLAM slice, oracle
detections, color-threshold detections, synthetic-trained YOLO, or a real image
detector. These modes are not interchangeable evidence. In all modes the camera
contributes semantic labels and image angles, while the LiDAR provides the
planar range anchor and, in `lidar_imu` mode, the SLAM backbone.

## Mathematical Block To ROS 2 Node Mapping

| Block | Current ROS 2 package/node | Inputs | Outputs | Status |
| --- | --- | --- | --- | --- |
| `YawDeskew_IMU(L)` | `monolidar_25d_slam/lidar_imu_slam_node` | `/scan`, `/imu/data`, `/tf` | `/odom`, `/map`, debug scan/IMU diagnostics | Buildable SLAM slice; not the default pre-SLAM mode. |
| `DF-SLAM_2D(...)` | `monolidar_25d_slam/lidar_imu_slam_node` | deskewed scan state | `/map`, `map -> odom`, `/diagnostics` | Narrow implementation slice, not a final validated SLAM claim. |
| `Det(I)` dummy | `monolidar_25d_perception/dummy_detector_node.py` | timer only | `/detections` | Smoke-test only. |
| `Det(I)` color | `monolidar_25d_perception/color_surface_detector_node.py` | `/camera/image_raw`, `/camera/camera_info` | `/detections`, `/debug/color_detector_image` | Controlled simulation detector; image-only, not learned. |
| `Det(I)` YOLO | `monolidar_25d_perception/yolo_detector_node.py` | `/camera/image_raw`, `/camera/camera_info` | `/detections` or `/detections/yolo` in aggregation mode, `/debug/yolo_stats` | Optional image-only ONNX detector. |
| `Det(I)` YOLO+surface aggregation | `monolidar_25d_perception/detector_aggregator_node.py` | `/detections/yolo`, `/detections/surface`, optional `/detections/color` | `/detections`, `/debug/detector_aggregator_stats` | Optional image-only runtime merger when input detectors are image-only; useful for Gazebo structural-surface validation. |
| `Det(I)` oracle | `monolidar_25d_perception/oracle_detector_node.py` | `/camera/camera_info`, TF, controlled-world object config | `/detections`, `/debug/oracle_detection_markers` | Simulation/debug only; opt-in. |
| `CameraLiDARSectorFuse(...)` | `monolidar_25d_fusion/semantic_fusion_node` | `/detections`, `/scan`, `/camera/camera_info`, TF | `/semantic_observations`, fusion debug topics | Active vertical slice. |
| `SpatialMemory(...)` | `monolidar_25d_memory/semantic_memory_node` | `/semantic_observations` | `/semantic_objects`, `/semantic_markers`, memory debug topics | Active vertical slice. |
| Semantic 2.5D render | `monolidar_25d_memory/semantic_25d_renderer_node` | `/semantic_objects` | `/semantic_25d_markers`, `/semantic_25d_points` | Visualization/render slice using object height bands. |
| Fixed-height baseline | `monolidar_25d_slam/scan_25d_mapper_node` | `/scan`, TF | `/map_25d_baseline_points`, `/map_25d_baseline_markers` | Baseline/debug only. |
| Evaluation | `monolidar_25d_eval/evaluation_node` | semantic outputs, `/odom`, optional evaluation GT | `/metrics`, metrics CSV | Evaluation-only consumer of ground truth. |

## Topic Contracts

Sensor inputs:

```text
/scan                         sensor_msgs/msg/LaserScan              frame_id=laser_frame
/imu/data                     sensor_msgs/msg/Imu                    frame_id=imu_link
/camera/image_raw             sensor_msgs/msg/Image                  frame_id=camera_optical_frame
/camera/camera_info           sensor_msgs/msg/CameraInfo             frame_id=camera_optical_frame
/tf                           tf2_msgs/msg/TFMessage
/tf_static                    tf2_msgs/msg/TFMessage
```

Semantic pipeline:

```text
/detections                   monolidar_25d_msgs/msg/Detection2DArray
/semantic_observations        monolidar_25d_msgs/msg/SemanticObservation
/semantic_objects             monolidar_25d_msgs/msg/SemanticObjectArray
/semantic_markers             visualization_msgs/msg/MarkerArray
```

Geometry, mapping, and rendering:

```text
/map                          nav_msgs/msg/OccupancyGrid
/odom                         nav_msgs/msg/Odometry
/map_25d_baseline_points      sensor_msgs/msg/PointCloud2
/map_25d_baseline_markers     visualization_msgs/msg/MarkerArray
/semantic_25d_points          sensor_msgs/msg/PointCloud2
/semantic_25d_markers         visualization_msgs/msg/MarkerArray
```

Debug and diagnostics:

```text
/debug/raw_scan_points
/debug/deskewed_scan
/debug/imu_yaw_prior
/debug/scan_matching_cost
/debug/hessian_condition
/debug/selected_lidar_sector
/debug/semantic_fusion_markers
/debug/semantic_fusion_sync
/debug/semantic_fusion_rejections
/debug/semantic_association
/debug/semantic_memory_stats
/debug/color_detector_image
/debug/oracle_detection_markers
/diagnostics
```

Evaluation-only topics and artifacts:

```text
/sim/ground_truth/robot       nav_msgs/msg/Odometry
/sim/ground_truth/objects     monolidar_25d_msgs/msg/SemanticObjectArray
/metrics                      diagnostic_msgs/msg/DiagnosticArray
metrics CSV files             evaluation artifacts
```

Ground truth topics may be consumed only by `monolidar_25d_eval` or explicit
oracle/debug detector modes. They must not feed SLAM, fusion, memory, or
renderer nodes.

`monolidar_25d_eval/sim_ground_truth_publisher_node.py` is launched only from
`monolidar_25d_bringup/launch/eval.launch.py` when
`publish_sim_ground_truth:=true`. It publishes controlled-world object
descriptors with `class_name`, `position_map`, height bounds, `dynamic`, and
`persistent` fields. Optional robot GT from TF is disabled by default and is
valid only when the TF source is Gazebo/control truth.

## Frame Tree

```text
map
 -> odom
    -> base_footprint
       -> base_link
          -> laser_frame
          -> imu_link
          -> camera_link
             -> camera_optical_frame
```

Pre-SLAM mode publishes a temporary identity `map -> odom` transform. Real SLAM
mode must disable that static transform and publish `map -> odom` from the SLAM
node.

The camera optical frame is the projection frame. Any camera-LiDAR projection or
bbox-sector computation must use `camera_optical_frame`, not `camera_link`.

## Data Flow

1. Gazebo publishes sensor streams and TF through `ros_gz_bridge`.
2. A detector mode publishes canonical `/detections`.
3. `semantic_fusion_node` synchronizes detections with the latest scan and
   camera intrinsics, converts bbox or mask pixels to horizontal and vertical
   angles, selects a LiDAR sector, chooses robust range, and emits a
   `SemanticObservation`. For non-oracle detectors it applies explicit
   class-aware score, area, aspect-ratio, sector-width, timing, valid-beam,
   confidence, height, and TF gates. Rejections are published as diagnostics on
   `/debug/semantic_fusion_rejections` and mirrored in
   `/debug/semantic_fusion_sync` with enum-style reasons such as
   `invalid_bbox`, `low_score`, `small_area`, `stale_detection`,
   `empty_sector`, `low_valid_ratio`, `low_confidence`, `invalid_height`, and
   `tf_failure`.
4. `semantic_memory_node` associates observations by class and spatial hash,
   updates weighted object state, applies decay, and publishes semantic objects.
5. `semantic_25d_renderer_node` renders semantic object footprints and height
   bands to marker and point-cloud topics.
6. `evaluation_node` optionally compares outputs with evaluation-only ground
   truth and writes metrics CSV artifacts.

The final semantic 2.5D output path is `/semantic_25d_markers` and
`/semantic_25d_points`. The fixed-height `/map_25d_baseline_*` topics are kept
only for debugging and baseline comparison.

## Controlled Worlds

Committed Gazebo worlds currently cover:

| World | Architecture validation target |
| --- | --- |
| `empty_room` | Launch, bridges, TF, RViz fixed frame, sensor frame IDs, and baseline scan visualization. |
| `height_test` | Camera-LiDAR sector fusion, robust range selection, height-band estimation, memory, and renderer output. |
| `furniture_room` | Multi-class static object memory association and renderer class sizing. |
| `dynamic_room` | Dynamic-class handling, memory decay, and non-persistent dynamic objects. |
| `stress_sync` | Detection/scan timing, sync gates, stale detection rejection, and yaw/deskew diagnostics. |

`corridor_loop` is a planned validation world in the design documents, but it is
not a committed runnable world in the current repository. Do not cite
`corridor_loop` results until the world, launch support, and evaluation
descriptor are added.

## Detector Contract

`/detections` is the only detector output consumed by semantic fusion. Detector
nodes may publish mode-specific debug topics, but they must not publish semantic
observations or semantic objects.

Launch detector modes have the following boundaries:

| Mode | Runtime input | Intended use | Reporting boundary |
| --- | --- | --- | --- |
| `none` | No detector node; replayed `/detections` may be present | Bag replay or no-detection tests | State the provenance of recorded detections. |
| `dummy` | Timer/synthetic smoke-test generation | ROS graph smoke tests | Never report as detector or mapping performance. |
| `oracle` | Controlled-world object config, camera info, TF | Simulation/debug geometry validation | Label all results oracle-assisted. |
| `color` | `/camera/image_raw`, `/camera/camera_info` | Controlled Gazebo color/surface validation | Image-only but not a general real detector. |
| `yolo` | `/camera/image_raw`, `/camera/camera_info` | Runtime image detector with ONNX model | Report model provenance, especially synthetic-trained models. |
| `yolo_surface` | YOLO detections plus image-only surface/color detections | Optional structural-surface aggregation | Report as aggregation; do not call it a final learned surface detector. |

The canonical detector taxonomy lives in
`monolidar_25d_bringup/config/detector_classes.yaml`. Dummy, oracle, and color
detectors normalize aliases before publishing so `class_id` and `class_label`
use canonical class names such as `wall`, `low_wall`, `table`, `box`,
`cabinet`, `door`, `chair`, `sofa`, `person`, `dynamic_person`,
`moving_object`, and `unknown_object`.

`semantic_fusion.yaml`, `semantic_memory.yaml`, and renderer size parameters
keep manually aligned class lists because the C++ nodes currently consume ROS
parameters rather than parsing the taxonomy YAML directly. This duplication is
intentional for the current slice to avoid adding a new C++ YAML dependency.

The YOLO detector consumes only `/camera/image_raw` and `/camera/camera_info`
at runtime and publishes the same canonical detection contract. In
`detector_mode:=yolo_surface`, YOLO publishes to `/detections/yolo`, the
color/surface detector publishes to `/detections/surface`, and the detector
aggregator publishes the canonical `/detections` stream after class
normalization and NMS. This remains image-only at runtime when both input
detectors are image-only. The oracle detector is limited to geometry/fusion
validation, and the color detector is limited to controlled simulation
validation.

Real YOLO detections are assumed to be noisy: bbox jitter, false positives,
false negatives, wrong classes, and delayed timestamps are expected. Fusion
therefore exposes class-specific `tau_det_by_class`, `tau_area_min_by_class`,
`max_bbox_aspect_ratio_by_class`, `max_sector_width_rad`,
`max_detection_age_s`, optional temporal bbox smoothing, and optional
class-confidence priors. Range selection is parameterized as `center_beam`,
`min`, `quantile`, or `cluster`, and height ablations can use either the
camera-object distance `d_C` or selected LiDAR range `rho_hat`.
