# Runtime Performance Budget

This project is still in Gazebo/laptop validation. The Raspberry Pi 5 target is a
future deployment constraint, so these budgets are measurement targets rather
than hardware claims.

Report runtime measurements with the detector mode, pose source, machine, ROS
2/Gazebo environment, and whether YOLO used CPU or GPU. Do not convert a laptop
Gazebo profile into a Raspberry Pi 5 claim, and do not report synthetic-trained
YOLO throughput as evidence of real-detector accuracy.

## Measurement Boundaries

- `pre_slam` profiles include Gazebo pose/TF convenience and are not SLAM
  runtime evidence.
- `lidar_imu` profiles should include scan/IMU diagnostics and map update
  behavior.
- `oracle` detector profiles measure simulation/debug projection cost, not real
  perception cost.
- `color` detector profiles are controlled image-thresholding cost, not learned
  detector throughput.
- `yolo` and `yolo_surface` profiles must state ONNX model path, input size,
  execution provider, and whether the model is synthetic-trained or
  real-trained.

## Recommended Runtime Rates

- LiDAR processing: process every incoming A1M8-style scan, expected around
  10 Hz in simulation. Yaw de-skew and scan matching should fit inside one scan
  period; keep occupancy grid writes keyframe-triggered instead of updating the
  full grid for every scan.
- Detector: run image detections at 3-8 Hz. Use 3 Hz and smaller inputs for the
  conservative profile; higher rates are for laptop debugging only.
- Fusion: process detections as they arrive and keep per-detection fusion work
  low enough that bursts do not backlog. The fusion node publishes
  `fusion_processing_latency_ms` on `/debug/semantic_fusion_sync`.
- Semantic memory: update on semantic observations, keep decay/update work
  bounded by the spatial hash neighborhood, and publish memory/debug markers at
  2-5 Hz.
- Semantic markers: publish `/semantic_markers` and `/semantic_25d_markers` at
  2-5 Hz for RViz inspection. Point cloud rendering should be reduced or
  disabled for conservative profiling.

## Profiling Script

Use `scripts/profile_semantic_pipeline.sh` to collect a profile under ignored
`results/profiles/`:

```bash
scripts/profile_semantic_pipeline.sh --duration 90
```

That attaches to an already running ROS graph. To launch and profile a command:

```bash
scripts/profile_semantic_pipeline.sh --duration 90 -- \
  ros2 launch monolidar_25d_bringup full_sim.launch.py detector_mode:=color rviz:=false
```

The script records:

- wall time in `manifest.txt`,
- process CPU percent and RSS memory in `process_samples.csv`,
- `ros2 topic hz` logs for `/scan`, `/detections`, `/semantic_observations`,
  `/semantic_objects`, `/semantic_markers`, `/semantic_25d_markers`, and debug
  stats topics,
- detector latency from `/debug/yolo_stats` when a YOLO detector is active,
- fusion latency from `/debug/semantic_fusion_sync`,
- memory object count from `/debug/semantic_memory_stats` and
  `/semantic_objects`,
- semantic marker rates in `metrics_summary.json`.

When a command is passed after `--`, `/usr/bin/time -v` is used if available.
`perf stat` is optional and uses CPU/task events only, not energy events:

```bash
scripts/profile_semantic_pipeline.sh --perf --duration 90 -- \
  ros2 launch monolidar_25d_bringup full_sim.launch.py detector_mode:=yolo rviz:=false
```

If `perf` is blocked by kernel permissions, rerun without `--perf`; the script
still keeps the ROS, wall-time, CPU, and RSS samples.

## Runtime Presets

Source-tree copies are available at:

- `config/runtime/laptop_debug.yaml`
- `config/runtime/rpi5_conservative.yaml`

Installed ROS package copies are available after `colcon build` under:

- `monolidar_25d_bringup/config/runtime/laptop_debug.yaml`
- `monolidar_25d_bringup/config/runtime/rpi5_conservative.yaml`

The presets contain node sections for SLAM, detectors, fusion, memory, renderer,
and the fixed-height baseline/debug mapper. They do not add Raspberry Pi-specific
dependencies. Apply the relevant sections through the existing launch arguments
such as `slam_config`, `yolo_detector_config`, `semantic_fusion_config`, and
`semantic_memory_config`, or pass them directly when running individual nodes.

Example after sourcing the built workspace:

```bash
runtime_cfg="$(ros2 pkg prefix monolidar_25d_bringup)/share/monolidar_25d_bringup/config/runtime/rpi5_conservative.yaml"
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  detector_mode:=color rviz:=false \
  slam_config:="${runtime_cfg}" \
  yolo_detector_config:="${runtime_cfg}" \
  semantic_fusion_config:="${runtime_cfg}" \
  semantic_memory_config:="${runtime_cfg}"
```

The conservative preset reduces detector input size, disables heavy debug image
publication, lowers marker rates to 2 Hz, keeps occupancy updates keyframe-based,
and disables semantic point cloud rendering by default.
