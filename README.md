# MonoLiDAR 2.5D

ROS 2 Jazzy workspace for a semantic 2.5D indoor mapping system using one
monocular camera, one IMU, and one RPLIDAR A1M8-style 2D LiDAR.

The project claim is narrow: LiDAR and IMU provide the planar localization
backbone, the monocular camera provides semantic labels and image angles, and
camera-LiDAR sector fusion produces height-banded semantic observations stored
in a spatial semantic memory over the 2D map.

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

The current repository is a working pre-SLAM Gazebo/RViz simulation skeleton
with buildable vertical slices for detection, camera-LiDAR semantic fusion,
semantic memory, evaluation, ablations, and height-aware semantic rendering.
The fixed-height LiDAR extrusion mapper is a baseline/debug visualization only.

## What Is Claimed

- A ROS 2 Jazzy package layout for reproducible semantic 2.5D mapping work.
- A Gazebo validation harness with monocular camera, IMU, and 2D LiDAR topics.
- Explicit dummy, oracle/debug, color-based, YOLO ONNX, and YOLO+surface
  aggregation detector modes.
- Camera bbox/mask to LiDAR-sector fusion that publishes semantic observations.
- Spatial-hash semantic memory and marker output from semantic observations.
- A height-aware semantic renderer that uses semantic object height bands.
- Evaluation and ablation scripts that write artifacts without faking metrics.

## What Is Not Claimed

- This is not dense 3D reconstruction.
- The monocular camera does not directly provide metric depth.
- The 2D LiDAR does not measure full 3D object geometry.
- The oracle detector is simulation/debug only and uses controlled-world object
  descriptors; it is not a final image detector.
- Pre-SLAM mode uses Gazebo odometry/TF plus a temporary `map -> odom` static
  transform. It is not a replacement for the planned LiDAR-IMU SLAM stack.
- The real hardware launch is a skeleton for Raspberry Pi 5 bringup until it is
  actually run and validated on physical sensors.
- Placeholder or dummy outputs are for smoke tests only and are not research
  results.

## Sensor Setup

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

`camera_link` and `camera_optical_frame` are not interchangeable. Projection and
bbox-sector fusion use the optical frame convention.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Do not use global `pip` installs for this workspace. Prefer ROS/Ubuntu packages
through `rosdep` and `apt`; isolate and document any unavoidable Python
dependency.

## Real Hardware Skeleton

Gazebo remains the primary tested path. The real robot launch is a conservative
bringup skeleton for Raspberry Pi 5 + Camera Module 3 + A1M8-style LiDAR + IMU;
it does not start fake sensor data or external driver nodes by default.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup real_robot.launch.py --show-args
```

The hardware contract placeholder is installed from
`monolidar_25d_bringup/config/real_robot/rpi5_a1m8_camera3.yaml`. Bringup steps,
bag recording, replay, TF checks, and unvalidated hardware items are documented
in `docs/real_hardware_bringup.md`.

## Run Pre-SLAM Simulation

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=empty_room detector_mode:=dummy use_sim_time:=true rviz:=true
```

Pre-SLAM mode preserves the existing launch flow and publishes an identity
`map -> odom` transform for visualization. Disable it only when a SLAM node owns
`map -> odom`:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  slam_mode:=lidar_imu pre_slam_static_map_tf:=false use_sim_time:=true
```

## Run Height Test

The height-test world contains controlled colored objects and surfaces for
validating camera-conditioned height bands:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=dummy use_sim_time:=true rviz:=true
```

Equivalent helper scripts are available from the repository root:

```bash
./scripts/run_height_test_oracle.sh
./scripts/run_height_test_color.sh
```

## Detector Contract

All detector modes publish the same canonical `/detections` topic:

```text
/detections  monolidar_25d_msgs/msg/Detection2DArray
```

`/detections` is the only detector output consumed by `semantic_fusion_node`.
Mode-specific topics such as `/debug/color_detector_image` and
`/debug/oracle_detection_markers` are debug-only.

The canonical class taxonomy is installed from
`monolidar_25d_bringup/config/detector_classes.yaml`. Detector implementations
normalize aliases before publishing, so `class_id` and `class_label` use
canonical names: `wall`, `low_wall`, `table`, `box`, `cabinet`, `door`,
`chair`, `sofa`, `person`, `dynamic_person`, `moving_object`, or
`unknown_object`. Height priors
in the taxonomy are soft fallback metadata only; fusion height output still
comes from camera angles and LiDAR sector range.

`detector_mode:=yolo` starts an image-only ONNX Runtime detector. It consumes
`/camera/image_raw` plus `/camera/camera_info` and publishes canonical
`/detections`; it does not subscribe to Gazebo ground truth, semantic
observations, semantic objects, or evaluation topics. Oracle mode is only for
geometry/fusion validation; color mode is controlled simulation validation from
camera pixels.

`detector_mode:=yolo_surface` keeps YOLO on `/detections/yolo`, starts the
camera-only color/surface detector on `/detections/surface`, and merges both
streams through `detector_aggregator_node.py` into the canonical `/detections`
topic. Runtime remains image-only when both input detectors consume only
`/camera/image_raw` and `/camera/camera_info`. This optional mode is useful for
Gazebo structural-surface validation because YOLO object categories are weak for
walls and doors unless custom trained; the surface input can later be replaced
by a trained segmentation detector. The aggregator normalizes classes, applies
per-class NMS by default, and publishes detector-source counts on
`/debug/detector_aggregator_stats` because the detection message has no source
field.

## Run Oracle Detector

The oracle detector is opt-in, simulation/debug only, and publishes detections
from controlled-world object descriptors. It may use TF and configured object
geometry, but mapping, fusion, memory, and renderer nodes must not consume
Gazebo ground truth directly.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
```

Check output:

```bash
ros2 topic echo /detections --once
ros2 topic echo /debug/oracle_detection_markers --once
```

## Export Synthetic YOLO Dataset

The exporter is offline dataset tooling for controlled Gazebo worlds. It
attaches to a running simulation, records `/camera/image_raw`, pairs frames with
oracle-projection `/detections`, and writes YOLO-format images and labels under
`datasets/`. It does not launch runtime mapping and must not be imported by
fusion, memory, renderer, or SLAM nodes.

Strict warning: these labels are synthetic simulation labels from controlled
world geometry/oracle projection. They are suitable for controlled Gazebo YOLO
training or validation only. They are not evidence of a real-world trained
detector and must not be reported as final detector performance.

Start the simulation in one terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=false
```

Then run the attach-only exporter from the repository root:

```bash
cd /home/uki/codex_ws/2_5d
python3 scripts/export_yolo_dataset_from_gazebo.py \
  --world height_test \
  --output datasets/yolo_height_test_debug \
  --frames 20 \
  --rate 2 \
  --detector-source oracle_projection
```

The dataset layout is:

```text
images/train
images/val
labels/train
labels/val
data.yaml
dataset_manifest.json
```

`dataset_manifest.json` records the world, git commit, class map, image size,
label source, timestamp, and the synthetic-label warning. Generated datasets and
model weights are ignored by git.

## Run Color Detector

The color detector consumes camera imagery only and segments controlled
simulation colors. It does not use Gazebo ground truth and is not a learned
detector.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=color use_sim_time:=true rviz:=true
```

Debug image output:

```bash
ros2 topic echo /debug/color_detector_image --once
```

## Run YOLO ONNX Detector

The YOLO runtime node is optional and requires an ONNX model plus `onnxruntime`
available in the ROS Python environment. Do not install Python packages with
global `pip`; prefer an OS/package-managed route or a documented isolated
environment. If `onnxruntime` is unavailable, `model_path` is missing, or the
class map cannot be loaded, the node exits with an explicit error and publishes
no fake detections.

The default config is installed from
`monolidar_25d_bringup/config/yolo_detector.yaml` and points at the ignored
artifact `models/yolo/monolidar_yolo_sim.onnx`, produced by the offline tooling
under `tools/yolo/`.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=yolo use_sim_time:=true rviz:=true
```

Optional YOLO plus structural surface aggregation:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=yolo_surface use_sim_time:=true rviz:=true
```

Supported ONNX outputs are Ultralytics YOLOv8/YOLOv11 raw detect tensors
`[1, 4+C, N]` or `[1, N, 4+C]`, and post-NMS tensors `[1, N, 6]`/`[N, 6]` with
`x1, y1, x2, y2, score, class_id`. The configured `class_map_yaml` order must
match the model class order. Bounding boxes are letterboxed to the configured
input size and mapped back to the original image coordinates before publishing.

Debug outputs:

```text
/debug/yolo_detector_image
/debug/yolo_stats
/debug/detector_aggregator_stats
```

## Run Semantic Fusion

`semantic_fusion_node` subscribes to `/detections`, `/scan`, and
`/camera/camera_info`, maps detections to LiDAR sectors, chooses robust sector
range, estimates a height band from image vertical angles, and publishes
`/semantic_observations`.

Start the semantic pipeline against live simulation:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup semantic_pipeline.launch.py \
  detector_mode:=oracle world:=height_test use_sim_time:=true
```

When replaying a bag that already contains `/detections`, use
`detector_mode:=none`.

Fusion debug outputs:

```text
/debug/selected_lidar_sector
/debug/semantic_fusion_markers
/debug/semantic_fusion_sync
```

## Run Semantic Memory

Semantic memory is started by `semantic_pipeline.launch.py` by default. It
subscribes to `/semantic_observations` and publishes spatial-hash object memory:

```bash
ros2 topic echo /semantic_objects --once
ros2 topic echo /semantic_markers --once
```

To run fusion without memory:

```bash
ros2 launch monolidar_25d_bringup semantic_pipeline.launch.py \
  detector_mode:=none enable_memory:=false use_sim_time:=true
```

Memory debug outputs:

```text
/debug/semantic_association
/debug/semantic_memory_stats
```

Dynamic classes (`person`, `dynamic_person`, and `moving_object`) may appear in
the temporary memory layer, but `dynamic_never_persistent:=true` prevents them
from becoming persistent. See `docs/dynamic_object_protocol.md` for the
dynamic-room validation protocol and limitations.

## Run Height-Aware Renderer

The renderer consumes `/semantic_objects` and publishes final semantic 2.5D
visualization topics. It uses semantic object `z_min/z_max` bands; it does not
recover dense 3D shape.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup geometry_25d.launch.py \
  use_sim_time:=true start_baseline_mapper:=false start_semantic_renderer:=true
```

Renderer outputs:

```text
/semantic_25d_markers
/semantic_25d_points
```

Baseline/debug mapper outputs:

```text
/map_25d_baseline_markers
/map_25d_baseline_points
```

## Record Bag

Start a reproducible height-test oracle run and recorder:

```bash
./scripts/record_height_test.sh bags/height_test_oracle_01
```

The script launches `full_sim.launch.py` with `world:=height_test` and
`detector_mode:=oracle`, then records the fixed reproducibility topic set with
`bag_record.launch.py`. Stop with `Ctrl-C`.

Manual recorder command:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup bag_record.launch.py \
  output:=bags/height_test_oracle_01 storage:=mcap
```

## Replay Bag

Replay recorded detections and recompute semantic observations, memory, renderer
outputs, and evaluation metrics:

```bash
./scripts/replay_and_eval.sh bags/height_test_oracle_01 results/height_test_eval.csv
```

Manual replay in one terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 bag play bags/height_test_oracle_01 --clock
```

Then in another terminal:

```bash
ros2 launch monolidar_25d_bringup semantic_pipeline.launch.py \
  detector_mode:=none use_sim_time:=true
ros2 launch monolidar_25d_bringup geometry_25d.launch.py \
  use_sim_time:=true start_baseline_mapper:=false start_semantic_renderer:=true
```

## Run Evaluation

Evaluation is explicitly evaluation-only. It may subscribe to
`/sim/ground_truth/robot` and `/sim/ground_truth/objects` when those topics are
available, and writes a metrics CSV. Controlled-world object GT can be started
only from this evaluation workflow:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup eval.launch.py \
  use_sim_time:=true \
  publish_sim_ground_truth:=true \
  output_csv:=results/eval_metrics.csv
```

`publish_sim_ground_truth:=true` publishes `/sim/ground_truth/objects` from a
controlled-world JSON descriptor. The default descriptor is for `height_test`;
override `sim_ground_truth_config:=/path/to/objects.json` for other worlds.
Robot pose GT is optional and disabled by default because it is only valid when
the TF source is Gazebo/control truth:

```bash
ros2 launch monolidar_25d_bringup eval.launch.py \
  use_sim_time:=true \
  publish_sim_ground_truth:=true \
  publish_robot_ground_truth_from_tf:=true
```

Ground-truth topics are forbidden inputs for SLAM, fusion, semantic memory, and
the semantic 2.5D renderer. They may be consumed only by evaluation nodes or
explicit oracle/debug tooling.

Metrics are also published as diagnostics on `/metrics`.

## Run Ablation

Run all ablation configs over the same recorded bag:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d
python3 scripts/ablation_runner.py \
  --bag bags/height_test_oracle_01 \
  --configs monolidar_25d_bringup/config/ablation
```

Results are written under `results/ablation/<bag_name>/`. Configs that depend on
not-yet-implemented infrastructure write explicit skipped rows instead of fake
metrics.

## Expected Topics

Core runtime topics:

```text
/camera/camera_info
/camera/image_raw
/clock
/detections
/imu/data
/scan
/tf
/tf_static
```

Semantic pipeline topics:

```text
/semantic_observations
/semantic_objects
/semantic_markers
/semantic_25d_points
/semantic_25d_markers
```

Debug, baseline, and evaluation topics:

```text
/map
/odom
/map_25d_baseline_points
/map_25d_baseline_markers
/debug/selected_lidar_sector
/debug/semantic_fusion_markers
/debug/semantic_fusion_sync
/debug/semantic_association
/debug/semantic_memory_stats
/debug/color_detector_image
/debug/oracle_detection_markers
/metrics
/sim/ground_truth/robot
/sim/ground_truth/objects
```

`/sim/ground_truth/*` topics are evaluation-only and are published by
`eval.launch.py` only when `publish_sim_ground_truth:=true`.

Verify frame IDs:

```bash
ros2 topic echo /scan --once --field header.frame_id
ros2 topic echo /imu/data --once --field header.frame_id
ros2 topic echo /camera/image_raw --once --field header.frame_id
ros2 topic echo /camera/camera_info --once --field header.frame_id
```

Expected values are `laser_frame`, `imu_link`, `camera_optical_frame`, and
`camera_optical_frame`.

## Common Failure Modes

- `Package not found`: build the workspace and source `ros2_ws/install/setup.bash`.
- Gazebo launch fails: verify ROS 2 Jazzy, `ros_gz_sim`, and `ros_gz_bridge` are
  installed.
- RViz fixed-frame errors: confirm `pre_slam_static_map_tf:=true` in pre-SLAM
  mode or run a SLAM node that publishes `map -> odom`.
- No detections: check `detector_mode`, `/camera/camera_info`, and the detector
  debug topic for the selected detector.
- No semantic observations: check `/scan`, `/detections`,
  `/camera/camera_info`, `/debug/selected_lidar_sector`, and
  `/debug/semantic_fusion_sync`.
- No semantic objects: confirm `/semantic_observations` is publishing and
  `enable_memory:=true`.
- No semantic 2.5D markers: confirm `/semantic_objects` exists and
  `semantic_25d_renderer_node` is running.
- Bag replay duplicates old semantic outputs: exclude recorded semantic output
  topics or use `./scripts/replay_and_eval.sh`, which excludes them for
  recomputation.
- Evaluation has empty GT metrics: ground truth topics are optional and
  evaluation-only; missing GT must not be replaced with synthetic success rows.

## Reference Docs

The technical source of truth is in `docs/`:

- `docs/mono_imu_a1m8_formula_recipe_v2.pdf`
- `docs/mono_imu_a1m8_algorithm_recipe.pdf`
- `docs/mono_imu_a1m8_ros2_gazebo_simulation_recipe.pdf`
- `docs/architecture.md`
- `docs/experiments.md`
- `docs/limitations.md`
