PROMPT 8 — Evaluation node ve metrics CSV

Bu akademik seviyeyi başlatır. Ground truth sadece burada kullanılacak.

You are working in:

/home/uki/Masaüstü/2.5d

Implement evaluation_node for semantic 2.5D mapping metrics.

Context:
Ground truth must not be used by mapping/fusion/memory nodes.
Ground truth is allowed only in evaluation_node and oracle detector debug mode.

Goal:
Compute quantitative metrics for:
- pose if available
- semantic object position
- height error
- semantic precision/recall/F1
- runtime/latency if easy
- repeated observation stability

Inputs:
- /semantic_objects
- /semantic_observations optional
- /odom or estimated pose if available
- /sim/ground_truth/robot if available
- /sim/ground_truth/objects if available
- /clock

Outputs:
- /metrics if a Metrics msg exists or simple diagnostic topic
- CSV file under results/
  Example:
  results/height_test_oracle_metrics.csv

If ground truth topics do not exist yet:
- implement evaluation_node structure and CSV writer
- document missing GT input
- do not fake ground truth

Required object matching:
For estimated semantic objects and ground truth objects:
- match by class_name
- match by distance threshold tau_gt_match
- compute:
  e_obj = sqrt((x-x_gt)^2 + (y-y_gt)^2)
  e_h = abs(h-h_gt) where h=z_max-z_min
- TP, FP, FN
- precision, recall, F1

Pose metrics:
If estimated pose and ground truth robot pose available:
- e_pos
- e_yaw
- RMSE_pos
- RMSE_yaw

Repeated observation stability:
If observations are available:
- spatial std per object if possible

Runtime metrics:
At minimum log:
- message rates
- number of semantic objects
- timestamp lag if possible

Launch:
- monolidar_25d_bringup/launch/eval.launch.py

Config:
- monolidar_25d_bringup/config/eval.yaml

Acceptance:
1. Build passes.
2. Run:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
   ros2 launch monolidar_25d_bringup eval.launch.py use_sim_time:=true output_csv:=results/height_test_oracle_metrics.csv
3. If GT is available, CSV contains numeric metrics.
4. If GT is not available, node should warn clearly and still log available pipeline stats.
5. No mapping/fusion/memory node subscribes to ground truth.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add evaluation node and metrics logging"
