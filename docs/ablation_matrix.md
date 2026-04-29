# Ablation Matrix

This matrix is for paper-level comparison on the same rosbag or dataset.
Each row changes one mathematical or system choice while keeping the rest of
the semantic 2.5D chain fixed where the current implementation supports it.

Ablations are controlled comparisons, not a leaderboard. Keep the bag, world,
detector provenance, pose source, and evaluation ground truth source fixed
except for the axis named by the row. Report skipped rows explicitly.

Run with:

```bash
cd /home/uki/codex_ws/2_5d
python3 scripts/ablation_runner.py --bag /path/to/bag
```

Outputs are isolated under:

```text
results/ablation/<bag_name>/<config_name>/
```

The runner writes `summary.csv` under `results/ablation/<bag_name>/`.
The summary includes `config`, `status`, `metrics_path`, and `skip_reason`
columns. Skipped rows are part of the result: they document unavailable
capabilities instead of silently dropping comparisons.

## A1-A18

| ID | Config | Parameter changed | Expected metric affected | Interpretation rule |
| --- | --- | --- | --- | --- |
| A1 | `A1_center_beam_only` | `semantic_fusion_node.sector_mode=center_beam`, `range_selection_mode=center_beam` | Object XY error, height error, observation stability | Tests the single-beam baseline. Higher variance or missed objects indicates bbox sector aggregation is useful. |
| A2 | `A2_bbox_sector_min_range` | `range_selection_mode=min` | Object XY error, false positives, height error | Tests whether nearest-sector range is too foreground-biased. Compare only against A1, A3, A4 with the same detector and pose source. |
| A3 | `A3_bbox_sector_q020_surface_median` | `range_selection_mode=quantile`, objects use `object_range_quantile=0.20`, surfaces use `surface_range_quantile=0.50` | Object XY error, height error, precision/recall | Default robust sector range choice. Improvement over A2 supports robust range selection. |
| A4 | `A4_bbox_sector_cluster` | `range_selection_mode=cluster`, `tau_rho_cluster=0.35` | Object XY error, false positives, stability | Tests whether contiguous range clusters beat fixed quantiles on cluttered sectors. |
| A5 | `A5_no_temporal_gating` | `tau_sync=1000000.0`, `max_detection_age_s=-1.0`, `sigma_t=1000000.0` | Precision/recall, `fusion_sync_q_t_*`, lag sensitivity | This relaxes temporal rejection and makes `q_t` approximately one. Worse precision under delayed detections supports temporal gating. |
| A6 | `A6_temporal_gating_qt` | `tau_sync=0.50`, `max_detection_age_s=0.50`, `sigma_t=0.20` | Precision/recall, `fusion_sync_q_t_*`, rejected stale detections | Default temporal gate. Compare against A5 on the same bag and detector timestamps. |
| A7 | `A7_no_yaw_deskew` | `lidar_imu_slam_node.enable_deskew=false`, `deskew_mode=none` | Pose RMSE, map quality proxies, object XY error | Tests SLAM replay without yaw de-skew. Requires bagged `/scan` and `/imu/data`; recorded `/odom` is excluded. |
| A8 | `A8_yaw_only_imu_deskew` | `enable_deskew=true`, `deskew_mode=yaw_only_imu` | Pose RMSE, map quality proxies, object XY error | Tests documented yaw-only IMU de-skew. Compare against A7 only when SLAM recomputes pose from the same bag. |
| A9 | `A9_height_rho_hat` | `height_range_source=rho_hat` | Mean/RMSE height error | Tests height projection using selected LiDAR range directly. |
| A10 | `A10_height_d_c` | `height_range_source=d_c` | Mean/RMSE height error | Tests documented camera-object distance with camera/LiDAR offset. Improvement over A9 supports the offset-aware height model. |
| A11 | `A11_no_semantic_memory_direct_observations` | `enable_memory=false`, `output_mode=direct_observations` | Direct observation object metrics | Currently skipped: direct-observation evaluation is not implemented because evaluation expects `/semantic_objects`. Do not report fabricated direct-object metrics. |
| A12 | `A12_spatial_hash_semantic_memory` | `enable_memory=true`, default `semantic_memory_node` weighted spatial hash | Object count, precision/recall, stability, persistence | Default memory layer. Compare against A11 only after direct-observation evaluation exists. |
| A13 | `A13_oracle_detector` | `detector_mode=oracle`, recorded detections excluded | Upper-bound semantic association and geometry metrics | Simulation/debug only. Results must be labeled oracle-assisted and must not be compared as real detector performance. |
| A14 | `A14_color_detector` | `detector_mode=color`, recorded detections excluded | Detector precision/recall in controlled color worlds | Image-only controlled-world detector, not a learned detector. Report separately from YOLO and oracle. |
| A15 | `A15_yolo_detector` | `detector_mode=yolo`, recorded detections excluded, YOLO model required | Detector precision/recall, false positives, fusion stability | Runtime image-only YOLO. If the ONNX model is missing, the runner records a skipped row. |
| A16 | `A16_yolo_surface_aggregation` | `detector_mode=yolo_surface`, YOLO objects plus color surface aggregation | Surface recall, object precision/recall, fusion stability | Tests whether surface aggregation helps YOLO-based semantic memory. If the YOLO model is missing, the row is skipped. |
| A17 | `A17_pre_slam_pose_source` | `enable_slam=false`, recorded `/odom` and TF are replayed | Pose RMSE, object XY error | Pre-SLAM/reference replay mode. Interpret as a pose-source condition, not a SLAM claim. |
| A18 | `A18_lidar_imu_slam_pose_source` | `enable_slam=true`, recorded `/odom` and `/map` excluded | Pose RMSE, object XY error | Recomputes pose with `lidar_imu_slam_node`. Compare against A17 only on bags with `/scan` and `/imu/data`. |

## Metrics

The evaluation CSV and ablation summary expose the metrics needed by these
rows:

- Pose: `latest_pose_error_m`, `latest_yaw_error_rad`, `rmse_pos_m`,
  `rmse_yaw_rad`.
- Object geometry: `object_xy_error_m`, `rmse_object_error_m`,
  `memory_object_count`.
- Height: `height_error_m`, `rmse_height_error_m`.
- Semantics: `semantic_precision`, `semantic_recall`, `semantic_f1`.
- Stability: `repeated_observation_spatial_std_m`,
  `repeated_observation_height_std_m`.
- Timing: `semantic_objects_lag_s`, `semantic_objects_rate_hz`,
  `semantic_observations_rate_hz`, `fusion_sync_count`,
  `fusion_sync_q_t_latest`, `fusion_sync_q_t_mean`,
  `fusion_sync_q_t_min`, `fusion_sync_time_offset_s`,
  `artificial_detection_delay_s`.

Missing ground truth remains missing or `nan`. Do not replace missing values
with placeholders.

## Provenance Columns

Every ablation summary or paper table should include these fields when
available:

- `world`: e.g. `height_test`, `furniture_room`, `dynamic_room`, or
  `stress_sync`.
- `detector_mode`: `none`, `dummy`, `oracle`, `color`, `yolo`, or
  `yolo_surface`.
- `detector_provenance`: `replayed`, `dummy`, `oracle-assisted`,
  `controlled-color`, `synthetic-trained-yolo`, `real-trained-yolo`, or
  `mixed-trained-yolo`.
- `pose_source`: `pre_slam`, `lidar_imu`, or `replayed`.
- `ground_truth_source`: `none`, `controlled-world-eval`, or
  `held-out-real-labels`.
- `skip_reason`: required when a row cannot run because an ONNX model,
  evaluation path, bag topic, or launch dependency is unavailable.

These columns prevent oracle-assisted or synthetic-trained rows from being
mistaken for real-detector or real-hardware evidence.

## Forbidden Comparisons

- Do not compare A13 oracle results against A14 color or A15/A16 YOLO as
  detector performance unless the A13 row is explicitly labeled
  `oracle-assisted`.
- Do not claim A14 color detector results as real detector performance. It is
  controlled-world, image-only segmentation for simulation debugging.
- Do not report A15/A16 if the runner skipped them because the YOLO ONNX model
  is absent. A skipped model is not a zero score and not a failed detector.
- Do not compare range, height, memory, or temporal ablations across different
  bags, worlds, detector modes, or pose sources unless the comparison is
  explicitly about that changed axis.
- Do not feed `/sim/ground_truth/*` into SLAM, fusion, memory, or rendering.
  Ground truth is evaluation-only, and oracle detections must remain
  simulation/debug labeled.
- Do not present A11 direct-observation metrics until the direct-observation
  evaluation path exists. The current runner skips this row by design.
