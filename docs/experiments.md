# Experiments

All experiments should start from a clean build:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Record bags under `ros2_ws/bags/` or repository-root `bags/`. Write metrics
under `results/`. Both directories are ignored by default because they are
runtime artifacts.

## Reporting Rules

Every experiment report must state the world, detector mode, pose source, bag
or live run source, and whether evaluation ground truth was available. Do not
merge the following result categories:

| Category | Valid interpretation |
| --- | --- |
| `dummy` | Smoke-test ROS graph behavior only. |
| `oracle` | Oracle-assisted simulation/debug geometry and fusion validation. |
| `color` | Controlled-simulation camera-only detector validation. |
| `synthetic-trained yolo` | Learned detector behavior in the synthetic domain used for training/export. |
| `real-trained yolo` | Real detector behavior only when trained and evaluated with held-out real labels. |
| `pre_slam` | Gazebo/RViz development pose source, not a LiDAR-IMU SLAM result. |
| `lidar_imu` | Current buildable SLAM slice; report diagnostics and limitations with metrics. |

The camera contributes semantic labels and horizontal/vertical image angles. It
does not provide metric depth by itself. The LiDAR provides the planar range
anchor and, in `lidar_imu` experiments, the localization backbone.

## Synthetic YOLO Dataset Export

`scripts/export_yolo_dataset_from_gazebo.py` is offline tooling for detector
development. It runs in attach-only mode: first start a controlled Gazebo world
with `detector_mode:=oracle`, then run the exporter from the repository root to
record `/camera/image_raw` and oracle-projection `/detections` into YOLO
`images/train`, `images/val`, `labels/train`, `labels/val`, `data.yaml`, and
`dataset_manifest.json`.

Strict warning: exported labels are synthetic simulation labels generated from
controlled-world geometry/oracle projection. They are suitable for controlled
Gazebo YOLO training or validation only. They are not real-world training
evidence, not final detector performance, and must never be fed into runtime
mapping, fusion, memory, or renderer nodes.

Example:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=false
```

In another terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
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

Datasets under `datasets/` and model weights such as `*.pt` or `*.onnx` are
ignored by git. Commit only small configs or documentation needed to reproduce
the export.

## YOLO Training And ONNX Export

YOLO training is offline detector-development tooling. It must use the isolated
repository venv created by `tools/yolo/create_yolo_venv.sh`; do not install
Ultralytics or ONNX packages globally, and do not source `.venv_yolo` in normal
ROS 2 terminals unless you explicitly intend to run this tooling.

Create the venv:

```bash
cd /home/uki/codex_ws/2_5d
bash tools/yolo/create_yolo_venv.sh
```

Train or fine-tune from an exported Gazebo dataset:

```bash
cd /home/uki/codex_ws/2_5d
bash tools/yolo/train_yolo_sim.sh \
  --data datasets/yolo_height_test_debug/data.yaml \
  --model yolov8n.pt \
  --epochs 50 \
  --imgsz 640 \
  --device cpu \
  --project runs/yolo_2_5d
```

Use `--device 0` only on a machine where the isolated venv has a compatible
CUDA PyTorch installation. Training artifacts under `runs/` are ignored.

Export the trained checkpoint to ONNX:

```bash
cd /home/uki/codex_ws/2_5d
bash tools/yolo/export_yolo_onnx.sh \
  --model runs/yolo_2_5d/sim_finetune/weights/best.pt \
  --output models/yolo/monolidar_yolo_sim.onnx \
  --imgsz 640 \
  --device cpu
```

The default runtime config
`ros2_ws/src/monolidar_25d_bringup/config/yolo_detector.yaml` points to
`models/yolo/monolidar_yolo_sim.onnx`, but the ONNX file is an ignored artifact
and is not required to be committed.

Report detector provenance explicitly:

- `synthetic-trained`: trained or fine-tuned with Gazebo oracle labels. Report
  only as controlled simulation detector validation, not as real detector
  performance.
- `real-trained`: trained on real camera images with independently created
  labels and evaluated on held-out real data.
- `mixed-trained`: disclose all synthetic and real sources. Do not present it
  as real-world evidence without held-out real evaluation.

Runtime behavior with learned detections must be reported separately from
synthetic-trained detector development. YOLO detections are expected to include
bbox jitter, occasional false positives/negatives, wrong classes, and delayed
timestamps. The fusion node should be configured with explicit class-aware
score and area gates, max aspect-ratio gates, `max_detection_age_s`,
`max_sector_width_rad`, and rejection diagnostics before using YOLO outputs in
semantic-memory experiments. Missing YOLO model files are detector-level
runtime errors; fusion must not fabricate detections to cover that failure.

Inspect noisy-detector fusion behavior with:

```bash
ros2 topic echo /debug/semantic_fusion_rejections --once
ros2 topic echo /debug/semantic_fusion_sync --once
```

Expected rejection reason strings are `invalid_bbox`, `low_score`,
`small_area`, `stale_detection`, `empty_sector`, `low_valid_ratio`,
`low_confidence`, `invalid_height`, and `tf_failure`.

Fusion, memory, detector, pose-source, and height ablations are parameterized in
`monolidar_25d_bringup/config/ablation`. The final A1-A18 matrix and
interpretation rules are documented in `docs/ablation_matrix.md`.

## LiDAR-IMU SLAM Gazebo Validation

The `lidar_imu` SLAM mode is a Gazebo-evaluable backbone, not a final SLAM
claim. It must consume only `/scan`, `/imu/data`, static robot TF, and runtime
parameters. Gazebo `/odom`, Gazebo dynamic `/tf`, and any
`/sim/ground_truth/*` topics are forbidden inputs for this node.

Run:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=empty_room slam_mode:=lidar_imu use_sim_time:=true rviz:=true \
  slam_config:=$(ros2 pkg prefix monolidar_25d_bringup)/share/monolidar_25d_bringup/config/slam/lidar_imu_empty_room.yaml
```

Useful presets:

- `config/slam/lidar_imu_empty_room.yaml`
- `config/slam/lidar_imu_furniture_room.yaml`
- `config/slam/lidar_imu_stress_sync.yaml`

Required debug and health topics:

- `/debug/raw_scan_points`
- `/debug/deskewed_scan`
- `/debug/imu_yaw_prior`
- `/debug/scan_matching_cost`
- `/debug/hessian_condition`
- `/diagnostics`

Acceptance criteria:

- `/odom` publishes with `header.frame_id=odom` and
  `child_frame_id=base_footprint`.
- `/map` publishes as an occupancy grid in the `map` frame.
- In `slam_mode:=lidar_imu`, the SLAM node owns dynamic `map -> odom` and
  `odom -> base_footprint`; the pre-SLAM static `map -> odom` publisher is not
  running and Gazebo dynamic `/tf` is not bridged.
- A first map keyframe may bootstrap from the yaw-rate prediction, but later map
  updates are gated by scan health, pose fallback state, Hessian health, and
  keyframe translation/yaw thresholds.
- Weak scan, weak IMU, weak Hessian, scan-time fallback, and pose fallback are
  visible in `/diagnostics` instead of being silently hidden.
- `pre_slam` mode remains unchanged: it may use the temporary static
  `map -> odom` transform and Gazebo bridge config for visualization.

## Common Metrics

Report only metrics that are actually produced by the run. Do not fill missing
ground-truth metrics with placeholders.

For controlled Gazebo worlds, evaluation-only GT can be published with:

```bash
ros2 launch monolidar_25d_bringup eval.launch.py \
  use_sim_time:=true \
  publish_sim_ground_truth:=true \
  output_csv:=results/height_test_eval.csv
```

The default controlled-world descriptor is `height_test`; use
`sim_ground_truth_config:=/path/to/objects.json` for other worlds. These
`/sim/ground_truth/*` topics are forbidden inputs for fusion, memory, mapping,
and rendering. Missing GT must remain as missing or `NaN` metrics.

Core metrics:

- Pose: latest position error, latest yaw error, position RMSE, yaw RMSE.
- Object geometry: class-aware object count, true positives, false positives,
  false negatives, mean/RMSE planar object error.
- Height: mean/RMSE height-band error.
- Semantics: precision, recall, F1.
- Stability: repeated-observation spatial and height standard deviation.
- Runtime behavior: semantic object rate, observation rate, output lag, fusion
  sync count, `q_t`, and fusion time offset.
- Resource metrics: CPU, memory, and wall time when collected by the run
  wrapper or external profiler.

## empty_room

Purpose:

- Validate Gazebo launch, robot spawn, sensor bridges, TF, RViz fixed frame,
  and baseline scan visualization.
- Confirm no semantic objects are created unless a detector is explicitly run.

Run:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=empty_room detector_mode:=dummy use_sim_time:=true rviz:=true
```

Metrics:

- Sensor topic availability and frame IDs.
- TF availability from `map` to `laser_frame`, `imu_link`, and
  `camera_optical_frame`.
- Baseline mapper point/marker publication.
- No crash and no unlabelled research claims from dummy detections.

Acceptance criteria:

- `/scan`, `/imu/data`, `/camera/image_raw`, `/camera/camera_info`, `/tf`, and
  `/tf_static` publish.
- RViz opens with `map` as fixed frame.
- Pre-SLAM `map -> odom` transform is present when `slam_mode:=pre_slam`.

## corridor_loop

`corridor_loop` appears in the design roadmap but is not a committed runnable
world in the current repository. Leave it out of experiment tables, Gazebo
suite runs, and ablation summaries until the world file, launch support, and
evaluation descriptor are added.

## height_test

Purpose:

- Validate bbox/mask to LiDAR-sector fusion, robust range selection, height-band
  generation, semantic memory, and height-aware rendering.
- Compare oracle and color detector modes without feeding ground truth to
  fusion, memory, or renderer nodes.

Run oracle mode:

```bash
./scripts/run_height_test_oracle.sh
```

Run color mode:

```bash
./scripts/run_height_test_color.sh
```

Record:

```bash
./scripts/record_height_test.sh bags/height_test_oracle_01
```

Replay and evaluate:

```bash
./scripts/replay_and_eval.sh bags/height_test_oracle_01 results/height_test_eval.csv
```

Metrics:

- Detection count by class.
- Semantic observation acceptance/rejection counts through fusion diagnostics.
- Object planar error and height-band error when evaluation GT is available.
- Semantic precision, recall, and F1.
- Repeated-observation spatial and height stability.
- `/semantic_25d_markers` and `/semantic_25d_points` publication.

Acceptance criteria:

- Oracle run publishes `/detections`, `/semantic_observations`,
  `/semantic_objects`, `/semantic_markers`, `/semantic_25d_markers`, and
  `/semantic_25d_points`.
- Color run publishes `/debug/color_detector_image` and camera-derived
  `/detections`.
- Evaluation writes a CSV; rows with missing GT remain explicit missing/NaN
  values rather than invented results.

## furniture_room

Purpose:

- Validate semantic memory association with multiple static object classes and
  nearby surfaces.
- Exercise class-specific association thresholds and renderer class sizing.

Run:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=furniture_room detector_mode:=color use_sim_time:=true rviz:=true
```

Metrics:

- Per-class object count.
- Class-aware association success/failure from `/debug/semantic_association`.
- Object stability under repeated observations.
- Semantic precision/recall/F1 if evaluation GT is available.

Acceptance criteria:

- Static object memory persists for repeated observations.
- Memory debug stats report updates without uncontrolled object duplication.
- Renderer height bands remain bounded by room limits.

## dynamic_room

Purpose:

- Validate explicit dynamic-class handling and memory decay behavior.
- Keep dynamic-object experiments separate from static mapping claims.

Run:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=dynamic_room detector_mode:=oracle use_sim_time:=true rviz:=true
```

Memory-only policy stress:

```bash
scripts/run_dynamic_memory_test.sh
```

Metrics:

- Dynamic-class observation count.
- Dynamic object memory lifetime and decay.
- False persistence rate after dynamic object motion.
- `persistent_static_count` and `dynamic_persistent_violation_count`.
- Runtime rates for semantic observations and objects.

Acceptance criteria:

- Dynamic classes are labelled as dynamic in observations/objects when detected.
- Dynamic memories decay according to configured dynamic decay parameters.
- Dynamic objects do not become persistent when `dynamic_never_persistent:=true`.
- Static and dynamic claims are reported separately.

## stress_sync

Purpose:

- Stress detection-scan timing, yaw/deskew diagnostics, sector selection, and
  synchronization gates in asymmetric close-range geometry.

Run:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=stress_sync detector_mode:=color use_sim_time:=true rviz:=true
```

Ablation examples:

```bash
python3 scripts/ablation_runner.py \
  --bag bags/stress_sync_color_01 \
  --configs monolidar_25d_bringup/config/ablation
```

Metrics:

- Fusion time offset and `q_t` statistics.
- Accepted versus rejected detections from `/debug/semantic_fusion_sync`.
- Range-sector valid beam ratio and selected beam count.
- Pose and yaw errors when a SLAM/evaluation run supplies comparable data.

Acceptance criteria:

- Fusion rejects stale detections according to configured sync gates.
- Debug topics make every rejection reason inspectable.
- Ablation rows that require missing infrastructure are explicitly skipped.

## Ablation Protocol

Use the same recorded bag for every ablation in a set. The runner excludes
recorded semantic output topics so each config recomputes the pipeline outputs.

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d
python3 scripts/ablation_runner.py \
  --bag bags/height_test_oracle_01 \
  --configs monolidar_25d_bringup/config/ablation
```

Required report fields:

- Config ID and config name.
- Bag name and detector mode.
- Whether recorded detections were reused or recomputed.
- Metrics CSV path and status.
- Skip reason for disabled or not-yet-implemented ablations.
- Relevant parameters changed from the default config.

Never compare an oracle detector result as if it were a real image detector
result. Mark it as oracle-assisted geometry/fusion validation.
