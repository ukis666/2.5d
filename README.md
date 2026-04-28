# MonoLiDAR 2.5D ROS 2 Workspace

ROS 2 Jazzy workspace for a semantic 2.5D indoor mapping system using one monocular camera,
one IMU, and one 2D LiDAR similar to an RPLIDAR A1M8.

The scientific target is not dense 3D reconstruction. The target is a semantic 2.5D memory layer
over a 2D SLAM map:

```text
LiDAR + IMU -> yaw de-skew, 2D pose, distance-field scan matching, occupancy grid
Camera      -> semantic class, bbox/mask, horizontal angle, vertical angle
Fusion      -> bbox/mask -> LiDAR sector -> robust range -> 2.5D observation
Memory      -> spatial-hash semantic objects with p_M, z_min, z_max, confidence, covariance
```

Required final chain:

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

## Current State

This repository is currently a working pre-SLAM simulation skeleton:

- Gazebo starts with the robot model and sensors.
- RViz uses `map` as the fixed frame.
- `/scan`, `/imu/data`, `/camera/image_raw`, and `/camera/camera_info` are bridged from Gazebo.
- `full_sim.launch.py` publishes a temporary identity `map -> odom` static transform in pre-SLAM mode.
- A dummy detector can publish synthetic smoke-test detections.
- A simulation-only color detector can segment controlled-world colored surfaces from
  `/camera/image_raw` and publish `/detections` without Gazebo ground truth.
- An opt-in simulation-only oracle detector can project controlled-world object boxes to `/detections`
  for isolating camera/LiDAR fusion geometry from image detector errors.
- A fixed-height LiDAR extrusion mapper exists only as a baseline/debug visualization layer.
- A semantic height-aware renderer consumes `/semantic_objects` and publishes camera-conditioned
  variable-height 2.5D markers and points on `/semantic_25d_markers` and `/semantic_25d_points`.

The fixed-height LiDAR extrusion is not the final method. Its outputs must stay clearly named as
baseline/debug topics and must not be used as research evidence for semantic 2.5D mapping.

## Workspace Layout

The repository uses package boundaries that match the project documents:

```text
ros2_ws/src/monolidar_25d_description   URDF/Xacro, meshes, sensor calibration/config
ros2_ws/src/monolidar_25d_worlds        Gazebo worlds and models
ros2_ws/src/monolidar_25d_msgs          custom detection, observation, object messages
ros2_ws/src/monolidar_25d_slam          LiDAR-IMU SLAM and baseline geometry/debug mapping
ros2_ws/src/monolidar_25d_perception    detector, dummy detector, future oracle detector
ros2_ws/src/monolidar_25d_fusion        camera-LiDAR sector fusion
ros2_ws/src/monolidar_25d_memory        semantic object memory and markers
ros2_ws/src/monolidar_25d_eval          evaluation-only metrics and ground-truth consumers
ros2_ws/src/monolidar_25d_bringup       launch files, bridge config, RViz config
```

## Modes

Pre-SLAM mode is the current runnable mode. It uses Gazebo odometry/TF and a temporary static
`map -> odom` transform so RViz and debug nodes have a stable fixed frame. Disable it when a real
SLAM node owns `map -> odom`:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py use_sim_time:=true pre_slam_static_map_tf:=false
```

Future real SLAM mode must provide `map -> odom`, `/map`, pose diagnostics, yaw de-skew
diagnostics, and scan-matching diagnostics from `monolidar_25d_slam`.

Detector modes must remain explicit:

- `detector_mode:=dummy`: synthetic smoke-test detections only. Current default.
- `detector_mode:=color`: simulation-only deterministic HSV/RGB color segmentation from
  `/camera/image_raw` and `/camera/camera_info`. It publishes `/detections` plus
  `/debug/color_detector_image`, does not consume Gazebo ground truth, and is not a final YOLO or
  learned detector.
- `detector_mode:=oracle`: opt-in simulation/debug detector that uses controlled-world object
  descriptors, TF, and CameraInfo to publish `/detections` only. It is for geometry/fusion
  validation and must not be used as a final image detector or final mapping claim.
- `detector_mode:=none`: no detector node; fusion and memory remain idle until detections exist.
- real/image detector: future camera-only detector. It must not consume Gazebo ground truth.

Ground truth may be used only in `monolidar_25d_eval` or explicit oracle detector mode. The oracle
publishes detections, not semantic observations or semantic objects; final SLAM, fusion, memory, and
mapping nodes must not consume object ground truth directly.

The color detector thresholds live in
`ros2_ws/src/monolidar_25d_bringup/config/color_detector.yaml`. They are intended only for
controlled simulation worlds with deliberately colored semantic surfaces and objects. The detector is
useful for validating the image-driven camera/LiDAR fusion path without using oracle geometry.

## Controlled Test Worlds

Gazebo worlds live in `ros2_ws/src/monolidar_25d_worlds/worlds` and are installed with the
`monolidar_25d_worlds` package. The launch argument `world:=...` accepts either an absolute world
file path or one of these installed world names:

- `empty_room`: four walls and floor for basic LiDAR, IMU, camera, and TF validation.
- `height_test`: colored 0.5 m, 1.2 m, and 2.3 m blocks plus table and box objects for validating camera-conditioned `z_min` and `z_max`.
- `furniture_room`: table, chair-like block, cabinet, and labeled door/wall surface for bbox-sector fusion and semantic memory tests.
- `dynamic_room`: static clutter plus a simple person-like object driven by Gazebo's trajectory follower system for dynamic-object handling experiments.
- `stress_sync`: compact asymmetric room with nearby colored obstacles for fast yaw, time gating, and future yaw de-skew stress tests.

The semantic names and colors in these worlds are for controlled simulation, image segmentation
debugging, and future oracle/evaluation tooling. They must not be consumed by final SLAM, fusion,
memory, or mapping nodes.

Example height validation launch:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test use_sim_time:=true rviz:=true
```

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

For a clean rebuild:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
rm -rf build install log
colcon build --symlink-install
source install/setup.bash
```

Do not use global `pip` installs for this workspace. Prefer ROS/Ubuntu packages through `rosdep`
and `apt`; isolate and document any unavoidable Python dependency.

## Run Commands

Launch the current full simulation and semantic smoke-test pipeline:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py use_sim_time:=true rviz:=true detector_mode:=dummy
```

Useful launch arguments:

```bash
world:=empty_room
world:=height_test
world:=/absolute/path/to/world.world
detector_mode:=dummy
detector_mode:=color
detector_mode:=oracle
detector_mode:=none
rviz:=true
pre_slam_static_map_tf:=true
```

Run controlled height-test oracle detections:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
```

Verify oracle detections:

```bash
ros2 topic echo /detections --once
```

The oracle also publishes visible configured boxes on `/debug/oracle_detection_markers`. The built-in
controlled-world object config for `height_test` lives in
`monolidar_25d_perception/config/oracle_objects_height_test.json`.

## Dataset recording and offline replay

Record reproducible experiment bags with the fixed topic contract in
`bag_record.launch.py`. Start the simulation in one terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=false
```

Then start recording in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup bag_record.launch.py output:=bags/height_test_oracle_01
```

The helper script prints the same recording command and launches the height-test simulation:

```bash
/home/uki/codex_ws/2_5d/scripts/run_record_height_test.sh
```

The recorder subscribes to these reproducibility topics:

```text
/clock
/tf
/tf_static
/scan
/imu/data
/camera/image_raw
/camera/camera_info
/detections
/semantic_observations
/semantic_objects
/semantic_markers
/map_25d_baseline_points
/map_25d_baseline_markers
/semantic_25d_points
/semantic_25d_markers
/map
/odom
/diagnostics
/sim/ground_truth/robot
/sim/ground_truth/objects
```

The `/sim/ground_truth/*` topics are recorded only when an evaluation or oracle/debug publisher
exists. They must remain evaluation/oracle-only inputs and must not feed SLAM, fusion, memory, or
renderer nodes.

Inspect a completed bag:

```bash
ros2 bag info bags/height_test_oracle_01
```

Replay the bag with simulated time in one terminal:

```bash
ros2 bag play <bag> --clock
```

For the height-test example:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 bag play bags/height_test_oracle_01 --clock
```

Then launch the semantic pipeline against the replayed topics in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup semantic_pipeline.launch.py use_sim_time:=true detector_mode:=none
```

Use `detector_mode:=none` when consuming recorded `/detections`. For detector ablations, replay the
same bag and launch the detector mode under test with `use_sim_time:=true`.

## Running ablation experiments

Run all defined semantic 2.5D ablation configs over the same bag without RViz:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d
python3 scripts/ablation_runner.py --bag bags/height_test_oracle_01 --configs monolidar_25d_bringup/config/ablation
```

Relative bag paths resolve under `ros2_ws/` when needed, so the command above uses
`ros2_ws/bags/height_test_oracle_01` if `bags/height_test_oracle_01` is not present at the
repository root. Results are written to:

```text
results/ablation/<bag_name>/<config_name>/metrics.csv
results/ablation/<bag_name>/<config_name>/logs/
results/ablation/<bag_name>/summary.csv
```

Each config starts `ros2 bag play --clock`, the semantic pipeline with the config parameters, and
the evaluation node with a config-specific metrics CSV. Recorded semantic outputs are excluded from
playback so metrics come from the current run. Detector configs that start `oracle` or `color`
detectors also exclude recorded `/detections`; other configs consume recorded `/detections`.

Current ablation files are in
`ros2_ws/src/monolidar_25d_bringup/config/ablation`. Configs that depend on not-yet-implemented
infrastructure are explicit skips in `summary.csv`; they write a skipped `metrics.csv` and do not
fake result rows. At present, yaw-only de-skew (`A5`) waits for the IMU de-skew/SLAM slice, and
direct-observation evaluation without semantic memory (`A8`) waits for a direct observation metrics
path.

Run controlled image-based color detections:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=color use_sim_time:=true rviz:=true
```

Launch only Gazebo and the clock bridge:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup sim_world.launch.py use_sim_time:=true
```

Spawn the robot and Gazebo sensor bridge after the world is running:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup spawn_robot.launch.py use_sim_time:=true
```

Launch the optional geometry visualization layer while simulation is running. This starts the
LiDAR-only fixed-height baseline mapper and the semantic height-aware renderer by default:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup geometry_25d.launch.py use_sim_time:=true
```

Open RViz manually:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix monolidar_25d_bringup)/share/monolidar_25d_bringup/rviz/semantic_25d.rviz --ros-args -p use_sim_time:=true
```

## Topic Contracts

Input topics:

```text
/scan                 sensor_msgs/msg/LaserScan       frame_id=laser_frame
/imu/data             sensor_msgs/msg/Imu             frame_id=imu_link
/camera/image_raw     sensor_msgs/msg/Image           frame_id=camera_optical_frame
/camera/camera_info   sensor_msgs/msg/CameraInfo      frame_id=camera_optical_frame
/tf                   tf2_msgs/msg/TFMessage
/tf_static            tf2_msgs/msg/TFMessage
```

Semantic pipeline topics:

```text
/detections              monolidar_25d_msgs/msg/Detection2DArray
/semantic_observations   monolidar_25d_msgs/msg/SemanticObservation
/semantic_objects        monolidar_25d_msgs/msg/SemanticObjectArray
/semantic_markers        visualization_msgs/msg/MarkerArray
/debug/oracle_detection_markers   visualization_msgs/msg/MarkerArray   oracle/debug only
/debug/color_detector_image       sensor_msgs/msg/Image                 color-detector debug only
```

Baseline/debug topics:

```text
/map_25d_baseline_points    sensor_msgs/msg/PointCloud2
/map_25d_baseline_markers   visualization_msgs/msg/MarkerArray
```

Camera-conditioned semantic 2.5D renderer topics:

```text
/semantic_25d_points     sensor_msgs/msg/PointCloud2
/semantic_25d_markers    visualization_msgs/msg/MarkerArray
```

Evaluation-only topics and artifacts:

```text
/sim/ground_truth/robot     evaluation/oracle-only ground truth pose, message type TODO
/sim/ground_truth/objects   evaluation/oracle-only ground truth object list, message type TODO
/metrics                    evaluation metrics summary, message type TODO
metrics CSV files           evaluation artifacts written by monolidar_25d_eval
```

Current custom message files are in `ros2_ws/src/monolidar_25d_msgs/msg`. If a message contract is
changed, update the message definition, launch parameters, README, and AGENTS.md together.

## Verify Runtime

List topics:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 topic list | sort
```

Expected pre-SLAM topics include:

```text
/camera/camera_info
/camera/image_raw
/clock
/detections
/imu/data
/scan
/map_25d_baseline_markers
/map_25d_baseline_points
/semantic_25d_markers
/semantic_25d_points
/semantic_markers
/semantic_objects
/semantic_observations
/tf
/tf_static
```

Verify sensor frame IDs:

```bash
ros2 topic echo /scan --once --field header.frame_id
ros2 topic echo /imu/data --once --field header.frame_id
ros2 topic echo /camera/image_raw --once --field header.frame_id
ros2 topic echo /camera/camera_info --once --field header.frame_id
```

Expected:

```text
laser_frame
imu_link
camera_optical_frame
camera_optical_frame
```

Verify TF:

```bash
ros2 run tf2_ros tf2_echo map laser_frame
ros2 run tf2_ros tf2_echo map imu_link
ros2 run tf2_ros tf2_echo map camera_optical_frame
```

The intended pre-SLAM chain is:

```text
map -> odom -> base_footprint -> base_link -> laser_frame
map -> odom -> base_footprint -> base_link -> imu_link
map -> odom -> base_footprint -> base_link -> camera_link -> camera_optical_frame
```

`camera_link` and `camera_optical_frame` are not interchangeable. Projection and bbox-sector fusion
must use the optical frame convention.

## Development Rules

Keep ROS 2 Jazzy compatibility and use `ament` package conventions. Prefer C++ for core ROS nodes.
Python is acceptable for dummy/oracle detectors, evaluation scripts, and small tooling.

Do not rewrite the whole repository to make a narrow change. Do not remove the existing working
launch flow while adding new modules. Every sprint must end with:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
```

Every scientific module must expose diagnostics or debug topics sufficient to inspect its failure
modes. Placeholder outputs are allowed only for smoke tests and must be clearly named/documented.
Do not report dummy outputs, oracle outputs, or placeholder metrics as final research results.
