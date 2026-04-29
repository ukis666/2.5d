# MonoLiDAR 2.5D

## 1. Project Claim

This repository is a ROS 2 Jazzy workspace for a semantic 2.5D indoor mapping
system using one monocular camera, one IMU, and one A1M8-style 2D LiDAR. The
claim is intentionally narrow: LiDAR and IMU provide the planar range and
localization backbone, the monocular camera provides semantic labels and image
angles rather than metric depth, and camera-LiDAR sector fusion produces
height-banded semantic observations stored in a spatial semantic memory over a
2D map.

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

## 2. What Is Claimed / What Is Not Claimed

Claimed in this repository:

- A buildable ROS 2 Jazzy package layout for simulation-first semantic 2.5D
  mapping experiments.
- Gazebo/RViz workflows for monocular camera, IMU, 2D LiDAR, TF, semantic
  fusion, spatial semantic memory, evaluation, ablation, and height-aware
  rendering.
- Explicit detector modes: `none`, `dummy`, `oracle`, `color`, `yolo`, and
  `yolo_surface`.
- A reproducible controlled-world workflow for `height_test` with oracle,
  color, and optional YOLO detector modes.
- Evaluation and ablation tooling that records missing or skipped metrics
  instead of inventing success values.

Not claimed:

- This is not dense 3D reconstruction and does not recover object meshes.
- A monocular camera does not provide metric depth by itself.
- A 2D LiDAR does not observe full 3D geometry.
- Simulation, oracle-assisted, color-detector, synthetic-trained YOLO, and
  real-detector results are separate result categories.
- Oracle-assisted results use simulation/debug information and must be reported
  as oracle-assisted.
- A YOLO model trained only from Gazebo oracle labels is synthetic-trained and
  is not evidence of real-world detector performance.
- Real hardware performance has not been claimed by this repository unless a
  separate hardware report states the exact sensors, calibration, bags, and
  held-out evaluation used.

## 3. Sensor Setup And Frame Tree

Input topic contracts:

```text
/scan                         sensor_msgs/msg/LaserScan       frame_id=laser_frame
/imu/data                     sensor_msgs/msg/Imu             frame_id=imu_link
/camera/image_raw             sensor_msgs/msg/Image           frame_id=camera_optical_frame
/camera/camera_info           sensor_msgs/msg/CameraInfo      frame_id=camera_optical_frame
/tf                           tf2_msgs/msg/TFMessage
/tf_static                    tf2_msgs/msg/TFMessage
```

Frame convention:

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

Projection and bbox-sector fusion use `camera_optical_frame`. `camera_link` and
`camera_optical_frame` are not interchangeable.

## 4. Package Map

```text
monolidar_25d_description     URDF/Xacro, frames, sensor calibration files
monolidar_25d_worlds          Gazebo worlds
monolidar_25d_msgs            Detection, semantic observation, object messages
monolidar_25d_slam            LiDAR-IMU SLAM slice and baseline/debug mapper
monolidar_25d_perception      Dummy, oracle, color, YOLO, and aggregator nodes
monolidar_25d_fusion          Camera detection to LiDAR-sector semantic fusion
monolidar_25d_memory          Spatial-hash semantic memory and 2.5D renderer
monolidar_25d_eval            Evaluation-only metrics and simulation GT tools
monolidar_25d_bringup         Launch files, RViz, and runtime configs
```

Generated datasets, bags, YOLO weights, ONNX models, profiling output, and
metrics artifacts are runtime artifacts and are ignored by git.

## 5. Build Instructions

Use ROS 2 Jazzy. Do not install Python dependencies into the global interpreter
with `pip`; prefer ROS/Ubuntu packages or documented isolated environments.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Optional dependency checks:

```bash
ros2 pkg list | grep -E 'ros_gz|rviz2'
ros2 launch monolidar_25d_bringup full_sim.launch.py --show-args
```

## 6. Gazebo/RViz First-Run Instructions

Run the default pre-SLAM simulation:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=empty_room detector_mode:=dummy use_sim_time:=true rviz:=true
```

Reproduce the height-aware semantic pipeline in Gazebo/RViz:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
```

Equivalent helper scripts from the repository root:

```bash
./scripts/run_height_test_oracle.sh
./scripts/run_height_test_color.sh
```

Useful first checks:

```bash
ros2 topic echo /detections --once
ros2 topic echo /semantic_observations --once
ros2 topic echo /semantic_objects --once
ros2 topic echo /semantic_25d_markers --once
```

## 7. Controlled Worlds And What Each Validates

Committed Gazebo worlds:

```text
empty_room       Launch, bridges, TF, frame IDs, RViz fixed frame, baseline scan visualization
height_test      LiDAR-sector fusion, robust range, height bands, memory, 2.5D renderer
furniture_room   Multiple static object classes, nearby surfaces, association behavior
dynamic_room     Dynamic-label handling, memory decay, non-persistent dynamic objects
stress_sync      Detection/scan timing, stale detection rejection, yaw/deskew diagnostics
```

`height_test` is the primary reproducibility world for this sprint. The planned
`corridor_loop` world is not a committed runnable world in the current tree; do
not cite results for it until the world and its evaluation descriptor exist.

Run a headless controlled suite when Gazebo is available:

```bash
cd /home/uki/codex_ws/2_5d
python3 scripts/run_gazebo_experiment_suite.py \
  --worlds height_test \
  --detectors oracle,color \
  --slam-modes pre_slam \
  --duration-sec 30 \
  --rviz false \
  --evaluate true
```

## 8. Detector Modes

All detector modes publish the canonical topic consumed by fusion unless noted:

```text
/detections  monolidar_25d_msgs/msg/Detection2DArray
```

Mode meanings:

- `none`: starts no detector. Use this for bag replay when `/detections` is
  already recorded or when testing fusion without detections.
- `dummy`: publishes synthetic smoke-test detections. It is only for ROS graph
  checks and must not be used for reported results.
- `oracle`: simulation/debug mode. It projects configured controlled-world
  objects to detections and must be reported as oracle-assisted.
- `color`: camera-only controlled-simulation detector using image colors. It
  does not use Gazebo ground truth, but it is not a general real-world detector.
- `yolo`: camera-only ONNX Runtime detector. It consumes `/camera/image_raw`
  and `/camera/camera_info`; it must not subscribe to Gazebo ground truth,
  semantic observations, semantic objects, or metrics.
- `yolo_surface`: runs YOLO on `/detections/yolo`, image-only surface/color
  detection on `/detections/surface`, and merges them through the detector
  aggregator into `/detections`.

Example runs:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true

ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=color use_sim_time:=true rviz:=true

ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=yolo use_sim_time:=true rviz:=true

ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=yolo_surface use_sim_time:=true rviz:=true
```

Mode-specific debug topics include `/debug/oracle_detection_markers`,
`/debug/color_detector_image`, `/debug/yolo_stats`, and
`/debug/detector_aggregator_stats`.

## 9. Semantic Fusion And Memory Topics

Fusion subscribes to `/detections`, `/scan`, `/camera/camera_info`, and TF. It
maps bbox or mask pixels to image angles, selects a LiDAR sector, chooses a
robust range, estimates a height band, and publishes:

```text
/semantic_observations        monolidar_25d_msgs/msg/SemanticObservation
/debug/selected_lidar_sector
/debug/semantic_fusion_markers
/debug/semantic_fusion_sync
/debug/semantic_fusion_rejections
```

Semantic memory subscribes to `/semantic_observations`, performs class-aware
spatial-hash association and weighted updates, and publishes:

```text
/semantic_objects             monolidar_25d_msgs/msg/SemanticObjectArray
/semantic_markers             visualization_msgs/msg/MarkerArray
/debug/semantic_association
/debug/semantic_memory_stats
```

Ground truth topics are forbidden inputs for fusion and memory. Dynamic classes
may appear temporarily, but persistent dynamic-object claims must be evaluated
with the explicit dynamic-object protocol.

## 10. Height-Aware Renderer Outputs

The semantic renderer consumes `/semantic_objects` and publishes the final
semantic 2.5D visualization outputs:

```text
/semantic_25d_points          sensor_msgs/msg/PointCloud2
/semantic_25d_markers         visualization_msgs/msg/MarkerArray
```

Start only the geometry/rendering slice:

```bash
ros2 launch monolidar_25d_bringup geometry_25d.launch.py \
  use_sim_time:=true start_baseline_mapper:=false start_semantic_renderer:=true
```

The fixed-height mapper is a baseline/debug layer only:

```text
/map_25d_baseline_points      sensor_msgs/msg/PointCloud2
/map_25d_baseline_markers     visualization_msgs/msg/MarkerArray
```

## 11. YOLO Dataset/Export/Inference Workflow

Synthetic dataset export is offline tooling. Start a controlled Gazebo world
with oracle detections:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=false
```

Attach the exporter from the repository root:

```bash
cd /home/uki/codex_ws/2_5d
python3 scripts/export_yolo_dataset_from_gazebo.py \
  --world height_test \
  --output datasets/yolo_height_test_debug \
  --frames 20 \
  --rate 2 \
  --detector-source oracle_projection \
  --min-box-area 4 \
  --train-val-split 0.8
```

The exported labels are synthetic simulation labels from controlled-world
geometry/oracle projection. Report them as synthetic-trained if used for YOLO.

Create the isolated YOLO environment:

```bash
cd /home/uki/codex_ws/2_5d
bash tools/yolo/create_yolo_venv.sh
```

Train and export:

```bash
bash tools/yolo/train_yolo_sim.sh \
  --data datasets/yolo_height_test_debug/data.yaml \
  --model yolov8n.pt \
  --epochs 50 \
  --imgsz 640 \
  --device cpu \
  --project runs/yolo_2_5d

bash tools/yolo/export_yolo_onnx.sh \
  --model runs/yolo_2_5d/sim_finetune/weights/best.pt \
  --output models/yolo/monolidar_yolo_sim.onnx \
  --imgsz 640 \
  --device cpu
```

Runtime YOLO config is installed from
`monolidar_25d_bringup/config/yolo_detector.yaml`. If the ONNX model or
`onnxruntime` is unavailable, the detector should fail explicitly and publish no
fabricated detections.

## 12. Rosbag Record/Replay Workflow

Record a height-test oracle run:

```bash
cd /home/uki/codex_ws/2_5d
./scripts/record_height_test.sh bags/height_test_oracle_01
```

Manual recorder after launching a simulation:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup bag_record.launch.py \
  output:=bags/height_test_oracle_01 storage:=mcap
```

Replay and recompute downstream semantic outputs:

```bash
cd /home/uki/codex_ws/2_5d
./scripts/replay_and_eval.sh bags/height_test_oracle_01 results/height_test_eval.csv
```

For manual replay, play the bag with clock in one terminal and run the semantic
pipeline with `detector_mode:=none` in another terminal.

## 13. Evaluation Workflow

Evaluation is the only normal consumer of `/sim/ground_truth/*`. Start it with
controlled-world object GT:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup eval.launch.py \
  use_sim_time:=true \
  publish_sim_ground_truth:=true \
  output_csv:=results/eval_metrics.csv
```

Evaluation outputs:

```text
/metrics
results/*.csv
```

Report only metrics produced by the run. Missing ground truth, skipped YOLO
models, or disabled ablations must remain missing, `nan`, or explicitly
skipped.

## 14. Ablation Workflow

Ablations must replay the same bag for every row:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d
python3 scripts/ablation_runner.py \
  --bag bags/height_test_oracle_01 \
  --configs monolidar_25d_bringup/config/ablation
```

The A1-A18 matrix is documented in `docs/ablation_matrix.md`. Results are
written under `results/ablation/<bag_name>/`. Rows that require unavailable
models or not-yet-implemented evaluation paths are skipped with reasons.

## 15. SLAM Mode Distinction: pre_slam vs lidar_imu

`slam_mode:=pre_slam` is the default simulation development mode. It preserves
the existing Gazebo/RViz flow and may use Gazebo odometry/TF plus a temporary
identity `map -> odom` transform for visualization. It is not a LiDAR-IMU SLAM
performance claim.

`slam_mode:=lidar_imu` starts the buildable SLAM slice. In this mode the SLAM
node must own `map -> odom` and `odom -> base_footprint`, consume `/scan` and
`/imu/data`, and expose scan/IMU/pose diagnostics. Disable the pre-SLAM static
map transform:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=empty_room slam_mode:=lidar_imu \
  pre_slam_static_map_tf:=false use_sim_time:=true rviz:=true
```

Do not compare pre-SLAM Gazebo odometry results as if they were SLAM results.

## 16. Real Hardware Skeleton And Limitations

The hardware launch is a conservative skeleton for Raspberry Pi 5, Camera
Module 3, A1M8-style 2D LiDAR, and IMU bringup. It does not start fake sensor
data or external driver packages by default:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup real_robot.launch.py --show-args
```

Example skeleton launch:

```bash
ros2 launch monolidar_25d_bringup real_robot.launch.py \
  lidar_driver:=placeholder \
  camera_driver:=placeholder \
  imu_driver:=placeholder \
  detector_mode:=none \
  slam_mode:=lidar_imu \
  use_sim_time:=false
```

Before reporting hardware results, verify sensor frame IDs, camera intrinsics,
static extrinsics, timestamp offsets, LiDAR angle sign, IMU gyro-Z sign, driver
rates, and held-out detector evaluation. See
`docs/real_hardware_bringup.md`.

## 17. Common Failures And Debugging

- `Package not found`: build the workspace and source
  `ros2_ws/install/setup.bash`.
- Gazebo launch fails: verify ROS 2 Jazzy, `ros_gz_sim`, and `ros_gz_bridge`
  are installed.
- RViz fixed-frame errors: in pre-SLAM mode confirm
  `pre_slam_static_map_tf:=true`; in SLAM mode confirm the SLAM node publishes
  `map -> odom`.
- No camera or LiDAR data: check `/camera/image_raw`, `/camera/camera_info`,
  `/scan`, `/imu/data`, `/tf`, and `/tf_static`.
- No detections: check `detector_mode`, detector config paths, CameraInfo, and
  the selected detector debug topic.
- YOLO does not start: check the ONNX path, class map order, and `onnxruntime`
  availability without using global `pip`.
- No semantic observations: inspect `/detections`, `/scan`,
  `/camera/camera_info`, `/debug/selected_lidar_sector`, and
  `/debug/semantic_fusion_sync`.
- No semantic objects: confirm `/semantic_observations` is publishing and
  `enable_memory:=true`.
- No semantic 2.5D markers: confirm `/semantic_objects` exists and
  `semantic_25d_renderer_node` is running.
- Evaluation has empty GT metrics: confirm `eval.launch.py` was started with
  `publish_sim_ground_truth:=true`; never replace missing GT metrics with dummy
  values.

The source-of-truth design references are in `docs/`:

```text
docs/mono_imu_a1m8_formula_recipe_v2.pdf
docs/mono_imu_a1m8_algorithm_recipe.pdf
docs/mono_imu_a1m8_ros2_gazebo_simulation_recipe.pdf
docs/architecture.md
docs/experiments.md
docs/limitations.md
```
