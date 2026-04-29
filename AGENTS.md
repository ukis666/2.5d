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

The required final algorithmic chain is:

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

The current repository state is a working pre-SLAM Gazebo/RViz simulation skeleton. Preserve the
existing launch flow while replacing placeholders with narrow, buildable vertical slices. The
fixed-height LiDAR extrusion/debug mapper is only a baseline/debug layer; it is not the final
semantic 2.5D method.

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
- Do not rewrite the whole repository for a narrow task.
- Do not remove or break the current working Gazebo/RViz launch flow unless the user explicitly asks for that migration.
- Dummy outputs are allowed only for smoke tests. They must be clearly named, documented as non-final, and excluded from research claims.
- Gazebo ground truth may be consumed only by evaluation nodes or an explicit oracle detector/debug mode. It must not feed SLAM, fusion, memory, or final mapping nodes.

## Build Discipline

Every implementation step or sprint must end with:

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

## ROS 2 Topic Contracts

Use these topic contracts unless the docs are intentionally revised. Frame IDs are part of the contract for sensor inputs.

Input topics:

```text
/scan                         sensor_msgs/LaserScan              frame_id=laser_frame
/imu/data                     sensor_msgs/Imu                    frame_id=imu_link
/camera/image_raw             sensor_msgs/Image                  frame_id=camera_optical_frame
/camera/camera_info           sensor_msgs/CameraInfo             frame_id=camera_optical_frame
/tf                           tf2_msgs/TFMessage
/tf_static                    tf2_msgs/TFMessage
```

Semantic pipeline topics:

```text
/detections                   monolidar_25d_msgs/Detection2DArray
/semantic_observations        monolidar_25d_msgs/SemanticObservation
/semantic_objects             monolidar_25d_msgs/SemanticObjectArray
/semantic_markers             visualization_msgs/MarkerArray
```

Geometry, SLAM, and mapping topics:

```text
/map                          nav_msgs/OccupancyGrid
/map_25d_baseline_points      sensor_msgs/PointCloud2            baseline/debug only
/map_25d_baseline_markers     visualization_msgs/MarkerArray     baseline/debug only
/semantic_25d_points          sensor_msgs/PointCloud2            final semantic 2.5D output
/semantic_25d_markers         visualization_msgs/MarkerArray     final semantic 2.5D output
```

Evaluation-only topics and artifacts:

```text
/sim/ground_truth/robot       evaluation/oracle-only ground truth
/sim/ground_truth/objects     evaluation/oracle-only ground truth
/metrics                      evaluation metrics topic
metrics CSV files             evaluation artifacts
```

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

Detector modes must be explicit:

- `dummy`: synthetic smoke-test detections only; never use for reported results.
- `oracle`: simulation/debug detector that may use Gazebo truth; keep it opt-in and label outputs as oracle-assisted.
- real/image detector: consumes camera imagery only and must not consume ground truth.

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
- Every scientific module must expose useful diagnostics or debug topics. At minimum, SLAM should expose pose/scan-match diagnostics, fusion should expose rejection/range-sector diagnostics, memory should expose association/update diagnostics, and evaluation should expose metric summaries/artifacts.
- Avoid broad refactors while building the initial skeleton.
- Keep generated or vendored artifacts out of source unless the repository already establishes a pattern for them.
