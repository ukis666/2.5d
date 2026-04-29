# Final Baseline Lock

Audit date: 2026-04-29.

This file locks the current ROS 2 Jazzy baseline before YOLO or later academic
feature work. It records what exists now and intentionally does not claim final
YOLO, final SLAM performance, dense 3D reconstruction, or real hardware
readiness.

## Git State

- Current branch: `wip/codex-semantic-25d-20260429-0616`
- Audited source commit: `4127b9872cf861d987acb68af54503cb70abfead`
- Latest audited commit subject: `chore: audit and stabilize semantic 2.5D pipeline`
- Remote: `origin git@github.com:ukis666/2.5d.git`
- Local branch state at audit: 3 commits ahead of `origin/wip/codex-semantic-25d-20260429-0616`
- Untracked automation files were present under `.codex/` and `scripts/`; they
  were not part of this baseline code audit or package list.

## Package List

The workspace currently contains and builds these packages:

- `monolidar_25d_bringup`
- `monolidar_25d_description`
- `monolidar_25d_eval`
- `monolidar_25d_fusion`
- `monolidar_25d_memory`
- `monolidar_25d_msgs`
- `monolidar_25d_perception`
- `monolidar_25d_slam`
- `monolidar_25d_worlds`

## Installed Executables

Installed ROS executables reported by `ros2 pkg executables`:

- `monolidar_25d_eval evaluation_node`
- `monolidar_25d_fusion semantic_fusion_node`
- `monolidar_25d_memory semantic_25d_renderer_node`
- `monolidar_25d_memory semantic_memory_node`
- `monolidar_25d_perception color_surface_detector_node.py`
- `monolidar_25d_perception dummy_detector_node.py`
- `monolidar_25d_perception oracle_detector_node.py`
- `monolidar_25d_slam lidar_imu_slam_node`
- `monolidar_25d_slam scan_25d_mapper_node`

## Launch Entry Points

Installed bringup launch files:

- `full_sim.launch.py`: main Gazebo/RViz simulation flow.
- `sim_world.launch.py`: Gazebo world selection and clock bridge.
- `spawn_robot.launch.py`: robot state publishing, spawn, and sensor bridge.
- `semantic_pipeline.launch.py`: detector, fusion, and semantic memory.
- `geometry_25d.launch.py`: fixed-height baseline mapper and semantic renderer.
- `oracle_detection.launch.py`: oracle/debug detector only.
- `bag_record.launch.py`: reproducibility bag recording.
- `eval.launch.py`: evaluation-only metrics node.

Requested launch argument checks passed for:

```bash
ros2 launch monolidar_25d_bringup full_sim.launch.py --show-args
ros2 launch monolidar_25d_bringup semantic_pipeline.launch.py --show-args
```

`full_sim.launch.py` exposes `use_sim_time`, `world`, `detector_mode`,
`oracle_objects_config`, `color_detector_config`, `slam_mode`, `slam_config`,
`rviz`, and `pre_slam_static_map_tf`, plus included robot, bridge, semantic,
and geometry launch arguments.

`semantic_pipeline.launch.py` exposes `use_sim_time`, `detector_mode`,
`semantic_fusion_config`, `semantic_memory_config`, `enable_memory`, `world`,
`oracle_objects_config`, and `color_detector_config`.

## Detector Modes Wired

- `dummy`: smoke-test detections only.
- `oracle`: explicit simulation/debug detector using controlled object
  descriptors and TF projection to publish `/detections`.
- `color`: controlled-world image-only color segmentation from
  `/camera/image_raw` and `/camera/camera_info`; it is not a learned detector.
- `none`: starts fusion/memory without starting a detector, intended for bag
  replay or externally supplied `/detections`.

No YOLO or final learned detector is currently wired into the runtime launch
flow.

## Supported Worlds

World files installed by `monolidar_25d_worlds` and accepted by launch names:

- `empty_room`
- `height_test`
- `furniture_room`
- `dynamic_room`
- `stress_sync`

Only `height_test` currently has a non-empty built-in oracle object descriptor.
Other worlds fall back to the empty oracle config unless an explicit
`oracle_objects_config` path is supplied.

## Current Known Limitations

- Default runtime is pre-SLAM simulation. It uses Gazebo odometry/TF plus a
  temporary identity `map -> odom` transform for visualization.
- `lidar_imu_slam_node` is a buildable SLAM skeleton and diagnostics slice, not
  a final validated distance-field SLAM performance claim.
- The fixed-height `/map_25d_baseline_*` mapper is baseline/debug only.
- `semantic_fusion_node`, `semantic_memory_node`, and
  `semantic_25d_renderer_node` form a buildable semantic vertical slice, but
  detector quality and calibration still bound output quality.
- `oracle` detections are oracle-assisted simulation/debug inputs and must not
  be reported as real detector results.
- `color` detections are controlled-simulation image detections and must not be
  reported as general real-world perception.
- Evaluation ground truth is confined to evaluation/oracle-debug workflows.
  Mapping, fusion, memory, and renderer nodes must not consume Gazebo ground
  truth.
- CPU and memory metrics are not collected by the baseline build command unless
  an external profiler or wrapper is used.
- Real hardware readiness, robust field deployment, and final YOLO integration
  are not claimed by this baseline.

## Exact Build Result

Command run:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
```

Result:

```text
Starting >>> monolidar_25d_msgs
Starting >>> monolidar_25d_description
Starting >>> monolidar_25d_slam
Starting >>> monolidar_25d_worlds
Finished <<< monolidar_25d_description [0.09s]
Finished <<< monolidar_25d_worlds [0.10s]
Finished <<< monolidar_25d_slam [0.14s]
Finished <<< monolidar_25d_msgs [0.46s]
Starting >>> monolidar_25d_eval
Starting >>> monolidar_25d_fusion
Starting >>> monolidar_25d_memory
Starting >>> monolidar_25d_perception
Finished <<< monolidar_25d_perception [0.08s]
Finished <<< monolidar_25d_memory [0.11s]
Finished <<< monolidar_25d_eval [0.13s]
Finished <<< monolidar_25d_fusion [0.13s]
Starting >>> monolidar_25d_bringup
Finished <<< monolidar_25d_bringup [0.09s]

Summary: 9 packages finished [0.80s]
```

Post-build package check:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 pkg list | grep monolidar_25d
```

Result:

```text
monolidar_25d_bringup
monolidar_25d_description
monolidar_25d_eval
monolidar_25d_fusion
monolidar_25d_memory
monolidar_25d_msgs
monolidar_25d_perception
monolidar_25d_slam
monolidar_25d_worlds
```

## Height Test Commands

Oracle-assisted simulation/debug mode:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
```

Controlled color image detector mode:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=color use_sim_time:=true rviz:=true
```

No detector mode, for checking the simulation and pipeline without a detector
publisher:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py \
  world:=height_test detector_mode:=none use_sim_time:=true rviz:=true
```
