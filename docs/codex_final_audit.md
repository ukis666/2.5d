# Codex Final Audit

Audit date: 2026-04-29.

## Summary

The repository contains the requested ROS 2 Jazzy package layout, controlled
worlds, semantic detection/fusion/memory/rendering slices, bag/eval/ablation
workflow, SLAM skeleton, and reproducibility docs. The final build check passed:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Result: 9 packages finished successfully.

## Checklist

| Prompt | Status | Audit Notes |
| --- | --- | --- |
| 0 repository contract | Pass | `AGENTS.md`, `README.md`, `docs/repository_audit.md`, and `.codex/PROJECT_CONTRACT.md` document ROS 2 Jazzy scope, baseline/debug distinction, detector modes, pre-SLAM versus SLAM, topic contracts, and ground-truth restrictions. |
| 1 controlled worlds | Pass | `empty_room`, `height_test`, `furniture_room`, `dynamic_room`, and `stress_sync` worlds exist under `monolidar_25d_worlds/worlds`; worlds/models install through CMake; `full_sim.launch.py` and `sim_world.launch.py` accept supported world names while preserving `empty_room` default. |
| 2 oracle detector | Pass | `oracle_detector_node.py` publishes `/detections` and optional debug markers only; it uses controlled object configs, not direct semantic-object publishing; `detector_mode:=oracle`, `none`, `dummy`, and `color` are wired through launch. |
| 3 semantic fusion | Pass | `semantic_fusion_node` consumes `/detections`, `/scan`, `/camera/camera_info`, and TF; no Gazebo ground-truth use found; it publishes `/semantic_observations`, selected-sector/debug markers, and sync diagnostics with `q_t`. The Jazzy time conversion uses `timeFromNanoseconds(now().nanoseconds())`, not `rclcpp::Time::to_msg()`. |
| 4 semantic memory | Pass | `semantic_memory_node` subscribes only to `/semantic_observations`, publishes `/semantic_objects` and `/semantic_markers`, uses spatial hash association, weighted update, decay, and prevents dynamic classes from becoming persistent. |
| 5 height-aware renderer | Pass | Baseline fixed-height mapper remains on `/map_25d_baseline_*`; `semantic_25d_renderer_node` consumes `/semantic_objects`, publishes `/semantic_25d_points` and `/semantic_25d_markers`, renders from `z_min/z_max`, and publishes empty cleanup rather than fake semantic output when objects are absent. |
| 6 image/color detector | Pass | `color_surface_detector_node.py` consumes `/camera/image_raw` and `/camera/camera_info`, publishes `/detections` plus optional debug image, uses installed `color_detector.yaml`, and has no ground-truth dependency. |
| 7 rosbag record/replay | Pass | `bag_record.launch.py`, `scripts/record_height_test.sh`, `scripts/run_record_height_test.sh`, replay docs, and `.gitignore` coverage for bag artifacts are present. |
| 8 evaluation node | Pass | `evaluation_node` and `eval.launch.py` exist with `eval.yaml`; CSV under `results/` is supported; ground truth subscriptions are limited to evaluation; missing GT produces available stats/warnings rather than fake metrics. |
| 9 ablation runner | Pass | `scripts/ablation_runner.py` is executable; required ablation YAMLs exist; disabled/missing functionality is explicitly skipped, including the direct-observation path; runner does not require RViz and writes summary CSVs. |
| 10 LiDAR-IMU SLAM skeleton | Pass | `lidar_imu_slam_node` builds, publishes `/odom`, `/map`, debug scans, IMU/scan diagnostics, and supports `enable_deskew`; `full_sim.launch.py slam_mode:=lidar_imu` avoids duplicate static `map -> odom`. |
| 11 stress sync/de-skew | Pass | `stress_sync.world` exists; fusion exposes `q_t`, sync time offset, `tau_sync`, `sigma_t`, and `artificial_detection_delay_s`; SLAM exposes raw/deskewed scans; required stress ablation configs exist. |
| 12 reproducibility docs | Pass | `README.md`, `docs/architecture.md`, `docs/experiments.md`, `docs/limitations.md`, helper scripts, and `.gitignore` cover end-to-end reproduction and artifact exclusions. |

## Ground-Truth Boundary Check

Static search found `/sim/ground_truth/*` subscriptions only in
`monolidar_25d_eval`. Oracle detector uses controlled-world JSON descriptors
and publishes `/detections` only, with optional debug markers. No mapping,
fusion, memory, SLAM, or renderer node subscribes to Gazebo ground truth.

## Changed In This Audit

- Added `docs/repository_audit.md` because the Prompt 0 audit artifact was
  missing.
- Added `.codex/PROJECT_CONTRACT.md` because the Prompt 0 project contract was
  missing.
- Added this final checklist report at `docs/codex_final_audit.md`.

No algorithmic code was changed during the final audit.
