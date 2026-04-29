# Codex Project Contract

This repository implements a ROS 2 Jazzy semantic 2.5D indoor mapping system
with one monocular camera, one IMU, and one RPLIDAR A1M8-style 2D LiDAR.

The documented target chain is:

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

## Sprint Order

1. Repository audit and project contract.
2. Controlled Gazebo worlds.
3. Simulation-only oracle detector.
4. Camera-LiDAR semantic fusion.
5. Spatial-hash semantic memory.
6. Height-aware semantic 2.5D renderer.
7. Image-only color detector for controlled simulation.
8. Rosbag record/replay workflow.
9. Evaluation node and metrics CSV.
10. Ablation runner.
11. LiDAR-IMU SLAM skeleton.
12. Stress sync and de-skew validation.
13. Final reproducibility documentation.

## Allowed Scope

- Keep changes small, buildable, and aligned with the existing package layout.
- Preserve the current Gazebo/RViz launch flow unless a prompt explicitly asks
  to migrate it.
- Use C++ for core mapping, fusion, memory, SLAM, rendering, and evaluation
  nodes unless Python is clearly lower-cost for detector/debug/evaluation tools.
- Use controlled-world descriptors only in explicit oracle/debug detector mode.
- Keep the fixed-height LiDAR extrusion mapper as baseline/debug output.
- End implementation work with a real `colcon build --symlink-install` whenever
  the local environment can run it.

## Forbidden Scope

- Do not feed Gazebo ground truth into SLAM, semantic fusion, semantic memory,
  renderer, or mapping nodes.
- Do not publish semantic objects directly from detector nodes.
- Do not present dummy, oracle, placeholder, or missing-ground-truth metrics as
  final research results.
- Do not globally install Python packages with `pip`.
- Do not rewrite the repository or duplicate existing nodes, launch files,
  messages, or configs for a narrow sprint.

## Critical First Three Sprints

Success for the initial vertical chain is:

- `height_test.world` exists under `monolidar_25d_worlds/worlds`, installs with
  the package, and is selectable through `full_sim.launch.py world:=height_test`.
- `oracle_detector_node.py` is opt-in simulation/debug tooling, projects
  controlled object descriptors into `camera_optical_frame`, and publishes only
  `/detections` plus optional debug markers.
- `semantic_fusion_node` consumes `/detections`, `/scan`,
  `/camera/camera_info`, and TF; computes bbox-to-LiDAR sector, robust range,
  and `z_min/z_max`; publishes `/semantic_observations`; and does not consume
  ground truth.

## Build Contract

Baseline build command:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

If this command fails, fix only scoped build blockers or document the exact
blocker in `.codex/logs/` before ending the sprint.
