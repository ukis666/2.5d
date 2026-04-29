# Final Release Audit

Audit date: 2026-04-29

Audited repository commit: `fe708e88e1de5801cb1f84c7f67c9a42d4c40ca1`

## Build Result

Command:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Result: pass. `colcon build --symlink-install` completed with 9 packages finished.

## Launch Checks

All required launch files accepted `--show-args` after sourcing the built workspace.

| Launch file | Result | Notes |
| --- | --- | --- |
| `full_sim.launch.py` | Pass | Exposes `world`, `detector_mode`, SLAM, memory, renderer, baseline, and RViz arguments. |
| `semantic_pipeline.launch.py` | Pass | Exposes `detector_mode:=dummy,color,oracle,yolo,yolo_surface,none` and detector config paths. |
| `eval.launch.py` | Pass | Ground-truth publisher is opt-in through `publish_sim_ground_truth:=true`. |
| `bag_record.launch.py` | Pass | Records runtime topics and optional evaluation ground-truth topics to an ignored bag directory. |
| `real_robot.launch.py` | Pass | Conservative skeleton; real sensor drivers are placeholders unless launched externally. |

## Python Compile

Command: in-memory compile of all `*.py` files under `ros2_ws/src`, `scripts`, and `tools`, excluding virtualenv and cache directories.

Result: pass. 21 Python source files compiled without syntax errors.

## Detector Checks

| Mode | Result | Audit note |
| --- | --- | --- |
| `none` | Pass | `semantic_pipeline.launch.py detector_mode:=none enable_memory:=false use_sim_time:=false` started fusion without a detector. |
| `dummy` | Pass | `dummy_detector_node.py` started and published synthetic smoke-test detections on `/detections`. Not for reported results. |
| `oracle` | Pass | `oracle_detector_node.py` started with the `height_test` object descriptor and warns that it is simulation/debug only. |
| `color` | Pass | `color_surface_detector_node.py` started with the committed color config and consumes camera imagery only. |
| `yolo` | Explicitly skipped | `models/yolo/monolidar_yolo_sim.onnx` is not present in this checkout. The model path is intentionally ignored; the node must fail explicitly and publish no fabricated detections until a model and `onnxruntime` are available. |
| `yolo_surface` | Explicitly skipped for YOLO dependency | The color/surface detector and detector aggregator started cleanly. The YOLO side is skipped for the same missing ONNX model as `yolo`. |

## Ground-Truth Boundary Summary

Static search for `/sim/ground_truth/*`, object descriptor reads, and subscriptions confirmed:

- `monolidar_25d_eval/evaluation_node` is the only normal subscriber to `/sim/ground_truth/robot` and `/sim/ground_truth/objects`.
- `monolidar_25d_eval/sim_ground_truth_publisher_node.py` is evaluation-only and publishes controlled-world GT only when `eval.launch.py publish_sim_ground_truth:=true`.
- `monolidar_25d_perception/oracle_detector_node.py` reads controlled-world object descriptors only for explicit `detector_mode:=oracle` simulation/debug detections.
- `scripts/export_yolo_dataset_from_gazebo.py` is offline dataset tooling and consumes camera images plus detections; exported labels must be reported as synthetic simulation labels when oracle detections are the source.
- `bag_record.launch.py` records `/sim/ground_truth/*` topics when they exist, but it does not feed them into SLAM, fusion, memory, or rendering.
- No SLAM, fusion, memory, or renderer node subscribes to `/sim/ground_truth/*` or reads object descriptors.

## Gitignore And Artifact State

Ignored artifact coverage includes `build/`, `install/`, `log/`, `bags/`, `results/`, `datasets/`, `runs/`, `.venv_yolo/`, `models/yolo/`, and common model artifacts such as `*.onnx`, `*.pt`, `*.pth`, `*.engine`, `*.weights`, `*.safetensors`, and `*.tflite`.

No generated bags, results, datasets, model weights, build products, install products, or logs are staged for commit.

## README Claim Check

`README.md` does not claim dense 3D reconstruction, recovered meshes, real-world detector performance, or real-hardware results. Oracle, color, synthetic-trained YOLO, and real-detector results are separated, and oracle-assisted results are explicitly labeled as simulation/debug.

## Known Limitations

- Full Gazebo runtime demos were not run during this audit; launch argument checks and bounded node startup checks were run instead.
- The YOLO and YOLO-surface modes require an ignored local ONNX model at `models/yolo/monolidar_yolo_sim.onnx` and a ROS-compatible `onnxruntime` installation.
- The real robot launch is a skeleton and does not launch external physical sensor drivers by default.
- `slam_mode:=pre_slam` remains a simulation development mode and is not a LiDAR-IMU SLAM performance claim.
- Oracle detections and exported oracle-derived YOLO datasets are simulation/debug or synthetic-training artifacts, not final real detector evidence.

## Recommended Final Gazebo Demo Commands

Height-test oracle demo:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
```

Height-test color demo:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=color use_sim_time:=true rviz:=true
```

Height-test YOLO demo, only after `models/yolo/monolidar_yolo_sim.onnx` exists:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
test -f ../models/yolo/monolidar_yolo_sim.onnx
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=yolo use_sim_time:=true rviz:=true
```

Furniture-room YOLO-surface demo, only after `models/yolo/monolidar_yolo_sim.onnx` exists:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
test -f ../models/yolo/monolidar_yolo_sim.onnx
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=furniture_room detector_mode:=yolo_surface use_sim_time:=true rviz:=true
```

## Recording And Evaluation Commands

Start a demo in one terminal, then record in another terminal:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup bag_record.launch.py \
  output:=bags/height_test_oracle_01 storage:=mcap
```

Run evaluation with controlled-world object ground truth:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup eval.launch.py \
  use_sim_time:=true \
  publish_sim_ground_truth:=true \
  publish_robot_ground_truth_from_tf:=false \
  sim_ground_truth_config:=$(ros2 pkg prefix monolidar_25d_perception)/share/monolidar_25d_perception/config/oracle_objects_height_test.json \
  output_csv:=results/height_test_eval.csv
```

Replay an existing recorded bag and recompute downstream outputs:

```bash
cd /home/uki/codex_ws/2_5d
./scripts/replay_and_eval.sh bags/height_test_oracle_01 results/height_test_eval.csv
```
