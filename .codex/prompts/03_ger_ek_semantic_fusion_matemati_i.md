PROMPT 3 — Gerçek semantic fusion matematiği

Bu en kritik sprint. Kamera bbox → LiDAR sector → robust range → height band burada gerçeklenecek.

You are working in:

/home/uki/Masaüstü/2.5d

Implement the real semantic fusion node according to the mathematical and algorithmic recipe.

Current problem:
The project has camera, LiDAR, and IMU data, but the 2.5D output is not truly camera-conditioned. Existing fixed-height LiDAR extrusion does not react to visible object/wall height changes.

Goal of this sprint:
Implement semantic_fusion_node so that /detections + /scan + /camera/camera_info + TF produce /semantic_observations with meaningful:
- class_name
- position_map
- z_min
- z_max
- confidence
- covariance_xy
- dynamic flag

Do NOT implement semantic memory in this sprint unless a minimal compatibility fix is required.
Do NOT implement SLAM in this sprint.
Do NOT use Gazebo ground truth inside semantic_fusion_node.
semantic_fusion_node only consumes normal sensor/detection topics.

Inputs:
- /detections : monolidar_25d_msgs/Detection2DArray
- /scan : sensor_msgs/LaserScan
- /camera/camera_info : sensor_msgs/CameraInfo
- /imu/data optionally for pitch beta_B if easy; otherwise initial beta_B=0 with parameter and TODO
- /tf and /tf_static

Output:
- /semantic_observations : use existing message type. If existing message type is insufficient, minimally extend messages in a controlled way and update dependent packages.
- /debug/selected_lidar_sector as MarkerArray or suitable debug topic
- /debug/semantic_fusion_markers as MarkerArray if useful
- diagnostics/logs for rejected detections and gating scores

Required algorithm:

1. Cache latest LaserScan.
2. Cache latest CameraInfo.
3. For each Detection2D D_j:
   - validate u1 < u2, v1 < v2
   - clamp bbox to image boundaries
   - reject score < tau_det
   - reject area < tau_area_min
   - get t_D from detection header
   - choose nearest/latest scan; compute time offset to scan reference time t_r
   - compute q_t = exp(-(t_D - t_r)^2 / (2 sigma_t^2))
   - reject or downweight if abs(t_D - t_r) > tau_sync

4. Precompute or compute LUT:
   theta[u] = atan((u - cx) / fx)
   phi[v] = atan((cy - v) / fy)

5. BBox to horizontal angle:
   u_L = u1
   u_R = u2
   alpha_B_L = theta_C + s_u * theta[u_L]
   alpha_B_R = theta_C + s_u * theta[u_R]

6. Convert to LiDAR frame:
   alpha_L = wrap(alpha_B_L - theta_L)
   alpha_R = wrap(alpha_B_R - theta_L)

7. Convert angle interval to beam indices:
   i_L = angleToBeamIndex(alpha_L)
   i_R = angleToBeamIndex(alpha_R)
   S_j = beam sector, including wrap-around if needed

8. Extract valid ranges:
   R_S = {rho_i | i in S_j and rho_min < rho_i < rho_max and finite}
   r_v = |R_S| / (|S_j| + eps)
   reject if R_S empty or r_v < tau_valid_ratio

9. Robust range:
   - object/ground-contact classes: rho_hat = Q0.20(R_S)
   - surface classes: rho_hat = median(R_S)
   - optionally implement cluster mode:
     consecutive beam range jumps > tau_rho start new cluster
     select best cluster by size, median range, MAD

10. Representative angle:
   alpha_hat_L = circular mean of selected sector or selected cluster beams

11. LiDAR point:
   p_L_obj = [rho_hat*cos(alpha_hat_L), rho_hat*sin(alpha_hat_L)]

12. Transform p_L_obj into base_link using TF or configured extrinsics:
   p_B_obj

13. Compute camera horizontal distance:
   d_C = norm(p_B_obj - c_B_xy)
   This is critical. Do NOT use rho_hat directly for height if camera-LiDAR offset exists.

14. Vertical angle:
   v_top = v1
   v_bottom = v2
   phi_top = phi[v_top] + beta_C + beta_B
   phi_bottom = phi[v_bottom] + beta_C + beta_B

15. Height:
   z_top = h_C + d_C * tan(phi_top)
   z_bottom = h_C + d_C * tan(phi_bottom)

16. Class policy:
   ground-contact classes:
      z_min = 0
      z_max = clip(z_top - z_bottom, 0, H_room)
   surface classes:
      z_min = clip(min(z_bottom, z_top), 0, H_room)
      z_max = clip(max(z_bottom, z_top), 0, H_room)
   general:
      z_min = clip(min(z_bottom, z_top), 0, H_room)
      z_max = clip(max(z_bottom, z_top), 0, H_room)

17. Map position:
   transform p_B_obj to map frame using TF:
   p_M_obj

18. Confidence:
   q_rho = exp(-MAD(R_S)/(sigma_rho_score + eps))
   q_alpha = exp(-Delta_alpha_j^2/(2*sigma_alpha_score^2))
   g_o = detection_score * r_v * q_rho * q_alpha * q_t
   optionally:
   g_final = g_o * exp(-trace(Sigma_pM)/sigma_map^2)
   reject if g_final < tau_g

19. Covariance:
   Implement a lightweight covariance estimate:
   sigma_rho^2 = sensor_sigma^2 + (1.4826*MAD(R_S))^2 + sigma_quantile^2
   sigma_alpha^2 = sigma_beam^2 + Delta_alpha_j^2/12 + sigma_extr_yaw^2
   Use these to fill covariance_xy[4] approximately.

20. Publish SemanticObservation.

Parameters:
- theta_C
- theta_L
- s_u
- beta_C
- beta_B default 0
- h_C
- camera_center_base_xy
- H_room
- tau_det
- tau_area_min
- tau_valid_ratio
- tau_sync
- sigma_t
- sigma_rho_score
- sigma_alpha_score
- tau_g
- object_classes
- surface_classes
- ground_contact_classes
- dynamic_classes
- range_selection_mode: quantile | cluster
- debug_publish

Add YAML config:
monolidar_25d_bringup/config/semantic_fusion.yaml

Acceptance:
1. Build passes.
2. Run:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
3. Verify:
   ros2 topic echo /detections --once
   ros2 topic echo /semantic_observations --once
4. For short object/wall in height_test:
   z_max should be smaller.
5. For tall object/wall:
   z_max should be larger.
6. If bbox vertical extent changes, z_min/z_max must change.
7. Debug logs must show:
   selected sector size
   valid range ratio
   rho_hat
   d_C
   z_min/z_max
   confidence
8. No Gazebo ground truth is used in semantic_fusion_node.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: implement camera-LiDAR semantic fusion and height bands"
