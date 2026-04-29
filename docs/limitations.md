# Limitations

This project targets semantic 2.5D indoor mapping, not dense 3D
reconstruction. The output is a semantic memory layer and height-aware
visualization over a 2D map.

The current validation is primarily Gazebo-based. Unless a separate report
contains physical sensor details, calibration, bags, held-out labels, and
metrics, this repository does not claim final real-world performance.

## Sensor Observability

- A monocular camera alone does not provide metric depth.
- An IMU alone does not provide drift-free position.
- A 2D LiDAR provides planar range, not full 3D object shape.
- LiDAR + IMU are the intended localization backbone.
- Camera detections provide class labels, bbox/mask geometry, and horizontal
  and vertical image angles.

## Height Interpretation

Height is a 2.5D band estimated from camera vertical angle and a LiDAR-derived
horizontal range anchor. It is not a recovered object mesh.

Important consequences:

- Height estimates depend on camera calibration, camera/LiDAR extrinsics, and
  the chosen LiDAR sector range.
- Occlusion, partial detections, and bbox truncation can bias `z_min/z_max`.
- A vertical band can represent a semantic object extent, not detailed surface
  geometry.
- Room-height clipping is a guardrail, not evidence of actual ceiling contact.

## Detector Dependence

Detector quality directly affects the semantic map.

- `dummy` detections are smoke-test inputs only.
- `oracle` detections are simulation/debug inputs only and must be labelled as
  oracle-assisted.
- `color` detections are controlled-simulation image detections and are useful
  for deterministic camera-only validation; they are not a general detector.
- `yolo_surface` is optional detector aggregation for YOLO object detections
  plus image-only structural surface cues. It is useful for Gazebo wall/door
  validation and can be replaced by a trained segmentation detector later; it
  must not be reported as a final learned surface detector.
- A YOLO model trained only from Gazebo oracle labels is synthetic-trained. It
  may be evaluated as controlled synthetic-domain inference, but not as
  real-world detector performance.
- Real image detector results must be reported separately from oracle, color,
  and `yolo_surface` detector results.

## Simulation Provenance

Simulation-only workflows must stay labeled:

- Oracle-assisted: any result using `detector_mode:=oracle`.
- Controlled color: any result using `detector_mode:=color`.
- Synthetic-trained YOLO: any YOLO model trained or fine-tuned with exported
  Gazebo oracle labels.
- Pre-SLAM: any result using Gazebo odometry/TF or the temporary identity
  `map -> odom` transform.

These labels are part of the result, not optional caveats.

## Pre-SLAM Versus Real SLAM

The default launch path is pre-SLAM simulation. It uses Gazebo odometry/TF and a
temporary identity `map -> odom` transform so the semantic pipeline can be
developed and visualized.

Real SLAM mode is a separate responsibility:

- It must own `map -> odom`.
- It must consume `/scan` and `/imu/data`.
- It must expose yaw deskew, scan-matching, pose, and map diagnostics.
- Its results must not be conflated with pre-SLAM Gazebo odometry results.

## Ground Truth Boundaries

Gazebo or configured object ground truth may be used only for:

- Evaluation nodes.
- Explicit oracle/debug detector modes.
- Offline analysis artifacts.

Ground truth must not feed final SLAM, fusion, memory, or renderer nodes. If a
result uses oracle detections, report it as oracle-assisted and do not claim it
as real image perception.

## Evaluation Limits

The evaluation node reports only the metrics available from the current run.
Missing ground-truth topics, incomplete detector outputs, or skipped ablations
must remain visible in the artifacts. Do not replace missing metrics with dummy
success values.

Controlled simulation ground truth is published only by the evaluation launch
path and only when `publish_sim_ground_truth:=true`. `/sim/ground_truth/*`
topics are not part of the algorithmic pipeline and must not be consumed by
SLAM, fusion, memory, or rendering nodes. Robot-pose GT is optional because a TF
source is valid for pose metrics only when it is Gazebo/control truth.

Runtime metrics such as CPU and memory may require an external profiler or
wrapper; when they are not collected, mark them as not collected.

## Dynamic Objects

Dynamic classes are intentionally excluded from persistent semantic map claims.
`person`, `dynamic_person`, and `moving_object` may appear temporarily in
`/semantic_objects`, but the default memory policy keeps
`dynamic_never_persistent:=true` and reports
`dynamic_persistent_violation_count` for validation. Passing this check does not
claim complete moving-object tracking; it only verifies that dynamic labels do
not pollute the persistent static semantic map in the configured validation
setup.
