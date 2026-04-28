# AGENTS.md

Guidance for coding agents working in this repository.

## Project Scope

This repository is for a ROS 2 Jazzy semantic 2.5D indoor mapping system using:

- one monocular camera,
- one IMU,
- one RPLIDAR A1M8-style 2D LiDAR.

The system target is not full 3D reconstruction. The intended architecture is:

```text
LiDAR + IMU: 2D pose, yaw de-skew, scan matching, occupancy map
Camera: semantic labels, bbox/mask, horizontal and vertical image angles
Fusion: bbox/mask -> LiDAR sector -> robust range -> 2.5D semantic observation
Memory: spatial-hash semantic object memory over the 2D SLAM map
```

Do not fake final research claims. Use placeholder implementations only when they are explicitly marked `TODO` and are buildable.

## Source Of Truth

Use the documents in `docs/` as the primary technical source:

- `docs/mono_imu_a1m8_formula_recipe_v2.pdf`
- `docs/mono_imu_a1m8_algorithm_recipe.pdf`
- `docs/mono_imu_a1m8_ros2_gazebo_simulation_recipe.pdf`

If code and docs disagree, pause and align the code with the docs unless the user explicitly asks to revise the documented design.

## Target Workspace Layout

The first objective is a compileable ROS 2 workspace skeleton under `ros2_ws/src`.

Target package architecture:

```text
monolidar_25d_description
monolidar_25d_worlds
monolidar_25d_msgs
monolidar_25d_slam
monolidar_25d_perception
monolidar_25d_fusion
monolidar_25d_memory
monolidar_25d_eval
monolidar_25d_bringup
```

Expected responsibilities:

- `monolidar_25d_description`: URDF/Xacro, meshes, sensor calibration/config.
- `monolidar_25d_worlds`: Gazebo worlds and models.
- `monolidar_25d_msgs`: custom message contracts such as detections, semantic observations, and semantic objects.
- `monolidar_25d_slam`: LiDAR-IMU SLAM, yaw de-skew, distance-field scan matching, occupancy grid.
- `monolidar_25d_perception`: detector node and oracle detector. Python is acceptable here when it is lower-cost.
- `monolidar_25d_fusion`: semantic fusion from camera detections and LiDAR sectors.
- `monolidar_25d_memory`: spatial-hash semantic memory, weighted updates, decay, marker output.
- `monolidar_25d_eval`: metrics, ablations, evaluation-only ground truth use.
- `monolidar_25d_bringup`: launch files and shared runtime configs.

Do not implement the full system in one pass. Build the skeleton first, then add narrow vertical slices.

## Language And Dependency Rules

- Core ROS 2 nodes must be C++ unless Python is clearly lower-cost for detector, oracle detector, evaluation scripts, or small tooling.
- Use ROS 2 Jazzy conventions for packages, launch files, parameters, messages, QoS, TF, and `ament`.
- Do not use global `pip` installs. They can break ROS 2 Python packages such as `cv_bridge`.
- Prefer ROS/Ubuntu packages through `rosdep` and `apt` where available.
- If a Python dependency is unavoidable, isolate it and document the choice. Do not mutate the system Python environment.

## Build Discipline

Every implementation step must end with:

```bash
cd ros2_ws
colcon build --symlink-install
```

or with a clear reason why it cannot be built yet.

Before building in a fresh shell, source ROS 2 Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
```

After a successful build:

```bash
source install/setup.bash
```

Keep changes small and buildable. If a package is added, include the minimal `package.xml`, `CMakeLists.txt` or `setup.py`, install rules, and any message generation wiring needed for `colcon build` to pass.

## ROS 2 Contracts From The Docs

Use these topic contracts unless the docs are intentionally revised:

```text
/scan                         sensor_msgs/LaserScan
/imu/data                     sensor_msgs/Imu
/camera/image_raw             sensor_msgs/Image
/camera/camera_info           sensor_msgs/CameraInfo
/detections                   monolidar_25d_msgs/Detection2DArray
/semantic_observations        monolidar_25d_msgs/SemanticObservation or array message
/semantic_objects             monolidar_25d_msgs/SemanticObjectArray
/semantic_markers             visualization_msgs/MarkerArray
/map                          nav_msgs/OccupancyGrid
/tf, /tf_static               TF
/sim/ground_truth/robot       evaluation-only ground truth
/sim/ground_truth/objects     evaluation-only ground truth
```

Ground truth from Gazebo must be consumed only by evaluation and oracle tooling. Do not feed ground truth into mapping, fusion, or semantic memory nodes.

## Frame Conventions

Follow the documented TF tree:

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

`camera_link` and `camera_optical_frame` are not interchangeable. Projection logic must use the optical frame convention.

## Algorithm Boundaries

Preserve the documented observability split:

- A monocular camera alone does not provide metric depth.
- An IMU alone does not provide drift-free position.
- A 2D LiDAR alone does not provide full 3D structure.
- LiDAR + IMU provide the localization backbone.
- Camera detections provide semantic class, bbox/mask, and vertical angle.
- The output is a semantic 2.5D memory layer on top of 2D SLAM.

Important implementation concepts from the docs:

- yaw-only LiDAR de-skew around scan midpoint,
- 4D planar state `[x, y, yaw, gyro_z_bias]`,
- distance-field scan matching,
- occupancy grid and keyframes,
- camera LUTs for horizontal and vertical angles,
- bbox/mask to LiDAR-sector mapping,
- robust range selection such as quantile or median over the sector,
- height band from `d_C * tan(phi)` with camera/LiDAR offset handled correctly,
- confidence and covariance gating,
- spatial-hash semantic memory with weighted updates and decay,
- raw semantic observations retained for possible loop-closure rebuild.

## Simulation And Evaluation

Use Gazebo simulation as a validation harness, not as hidden input to the algorithm.

Planned worlds from the docs:

- `empty_room`
- `corridor_loop`
- `furniture_room`
- `height_test`
- `dynamic_room`
- `stress_sync`

Evaluation should report pose, object position, height, semantic precision/recall/F1, runtime, CPU, memory, and ablations where available. Do not present placeholder metrics as final results.

## Implementation Style

- Prefer small package-by-package commits or patches.
- Keep placeholder nodes explicit and honest: publish nothing or minimal diagnostics unless the behavior is actually implemented.
- Use parameters for calibration, thresholds, frame IDs, and topic names.
- Add diagnostics/debug topics when implementing SLAM and fusion behavior.
- Avoid broad refactors while building the initial skeleton.
- Keep generated or vendored artifacts out of source unless the repository already establishes a pattern for them.

