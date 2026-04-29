# Repository Audit

Final audit date: 2026-04-29.

## Package Map

- `monolidar_25d_description`: robot URDF/Xacro and sensor calibration.
- `monolidar_25d_worlds`: controlled Gazebo worlds and lightweight model assets.
- `monolidar_25d_msgs`: detection, semantic observation, and semantic object messages.
- `monolidar_25d_slam`: fixed-height baseline mapper and LiDAR-IMU SLAM skeleton.
- `monolidar_25d_perception`: dummy, oracle/debug, and color-surface detectors.
- `monolidar_25d_fusion`: camera detection to LiDAR-sector semantic fusion.
- `monolidar_25d_memory`: spatial-hash memory and height-aware semantic renderer.
- `monolidar_25d_eval`: evaluation-only metrics node.
- `monolidar_25d_bringup`: launch, config, and RViz entry points.

## Nodes And Executables

- `scan_25d_mapper_node`: LiDAR-only fixed-height baseline/debug mapper.
- `lidar_imu_slam_node`: yaw de-skew, occupancy-grid, odom, map, and diagnostics skeleton.
- `dummy_detector_node.py`: smoke-test detections only.
- `oracle_detector_node.py`: simulation/debug projection from controlled object descriptors to `/detections`.
- `color_surface_detector_node.py`: deterministic image-only color segmentation for controlled worlds.
- `semantic_fusion_node`: `/detections` + `/scan` + `/camera/camera_info` + TF to `/semantic_observations`.
- `semantic_memory_node`: `/semantic_observations` to `/semantic_objects` and `/semantic_markers`.
- `semantic_25d_renderer_node`: semantic object height bands to `/semantic_25d_points` and `/semantic_25d_markers`.
- `evaluation_node`: evaluation-only metrics diagnostics and CSV output.

## Topic Contracts

Sensor inputs:

```text
/scan                         sensor_msgs/msg/LaserScan
/imu/data                     sensor_msgs/msg/Imu
/camera/image_raw             sensor_msgs/msg/Image
/camera/camera_info           sensor_msgs/msg/CameraInfo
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

Mapping, rendering, diagnostics, and evaluation:

```text
/map
/odom
/map_25d_baseline_points
/map_25d_baseline_markers
/semantic_25d_points
/semantic_25d_markers
/debug/selected_lidar_sector
/debug/semantic_fusion_markers
/debug/semantic_fusion_sync
/debug/semantic_association
/debug/semantic_memory_stats
/debug/raw_scan_points
/debug/deskewed_scan
/debug/imu_yaw_prior
/debug/scan_matching_cost
/debug/hessian_condition
/diagnostics
/metrics
```

Ground truth topics are evaluation/oracle-only:

```text
/sim/ground_truth/robot
/sim/ground_truth/objects
```

## Frame Assumptions

The documented frame tree is:

```text
map -> odom -> base_footprint -> base_link
  -> laser_frame
  -> imu_link
  -> camera_link -> camera_optical_frame
```

Projection and bbox-sector fusion use `camera_optical_frame`. Pre-SLAM mode
publishes a temporary identity `map -> odom`; `slam_mode:=lidar_imu` starts the
SLAM skeleton and avoids duplicating that TF owner.

## Launch Entry Points

- `full_sim.launch.py`: main Gazebo/RViz simulation flow.
- `sim_world.launch.py`: Gazebo world selection.
- `spawn_robot.launch.py`: robot spawn and bridge.
- `semantic_pipeline.launch.py`: detector, fusion, and memory pipeline.
- `geometry_25d.launch.py`: baseline mapper and semantic renderer.
- `oracle_detection.launch.py`: oracle detector only.
- `bag_record.launch.py`: reproducibility topic recording.
- `eval.launch.py`: evaluation metrics.

## Baseline Mapper Behavior

`scan_25d_mapper_node` extrudes valid LiDAR endpoints into fixed-height vertical
columns and publishes `/map_25d_baseline_points` and
`/map_25d_baseline_markers`. This is a baseline/debug layer only. It does not
consume camera detections, semantic observations, semantic memory, or ground
truth, and it should not be described as final semantic 2.5D mapping.

## Current Limitations

- The default runtime remains pre-SLAM; the LiDAR-IMU SLAM node is a buildable
  skeleton for incremental validation, not a final performance claim.
- Oracle detections are simulation/debug inputs from controlled descriptors and
  must be labelled as oracle-assisted.
- The color detector is deterministic controlled-world image processing, not a
  general detector.
- Ground truth is not available in the main pipeline and must remain confined to
  evaluation nodes or explicit oracle/debug mode.
- Evaluation CSVs report available stats and leave unavailable ground-truth
  metrics missing/NaN rather than inventing values.

## Build Status

Command run:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Result: passed, 9 packages finished.
