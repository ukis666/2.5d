PROMPT 10 — LiDAR-IMU SLAM skeleton + debug, henüz full performans değil

Bunu semantic pipeline doğrulandıktan sonra ver. Şu anda değilse bile hazır dursun.

You are working in:

/home/uki/Masaüstü/2.5d

Implement the LiDAR-IMU SLAM backbone skeleton with yaw de-skew, occupancy grid, and debug topics.

Important:
Do not try to implement a perfect SLAM system in one sprint.
Implement a buildable, debuggable backbone that follows the algorithmic recipe and can be improved incrementally.

Inputs:
- /scan
- /imu/data
- /tf

Outputs:
- /odom
- /map
- map -> odom TF if real SLAM mode enabled
- /debug/raw_scan_points
- /debug/deskewed_scan
- /debug/imu_yaw_prior
- /debug/scan_matching_cost
- /debug/hessian_condition
- /diagnostics

Required components:
1. ImuBuffer:
   - ring buffer
   - transform gyro to base if needed
   - store timestamps
   - estimate initial gyro z bias from static samples using median
   - compute mean yaw-rate over scan interval

2. Beam timing:
   - For LaserScan, compute alpha_i = angle_min + i*angle_increment
   - Assign t_i = t_scan + i*Delta_t_L
   - If scan.time_increment is zero, approximate using scan_time/N or parameter fallback

3. Yaw-only de-skew:
   t_r = t_scan + T_scan/2
   delta_psi_i = (omega_bar_z - b_omega)*(t_i - t_r)
   p_tilde_i = R(delta_psi_i)*p_i

4. Prediction:
   p_k^- = p_{k-1} + eta_t*(p_{k-1}-p_{k-2})
   psi_k^- = psi_{k-1} + omega_bar_z_c*Delta_t

5. Occupancy grid:
   - log-odds update on keyframes
   - publish nav_msgs/OccupancyGrid /map
   - ray free cells and occupied endpoint cells
   - local map size/resolution parameters

6. Distance field:
   - build from occupied cells
   - expose debug or internal structure
   - if full distance transform is too much, implement simple initial version with clear TODO

7. Scan matching:
   - implement skeleton Gauss-Newton if feasible
   - use Huber robust loss
   - use prior weights
   - compute Hessian condition
   - if not fully stable, fall back to prediction and mark pose_weak
   - do not fake high confidence

8. Health flags:
   - scan_weak
   - pose_weak
   - imu_weak
   - bad_hessian
   - publish diagnostics

Modes:
- pre_slam_static_map_tf remains available.
- real_slam mode should own map -> odom.
- full_sim.launch.py should not publish static map->odom when real SLAM is enabled.

Acceptance:
1. Build passes.
2. Run empty_room:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=empty_room use_sim_time:=true rviz:=true slam_mode:=lidar_imu
3. Verify:
   ros2 topic echo /map --once
   ros2 topic echo /odom --once
   ros2 topic echo /debug/deskewed_scan --once
   ros2 topic echo /diagnostics --once
4. Robot motion should update odom.
5. Occupancy grid should roughly align with walls in empty_room.
6. If scan matching is weak, node must report weak health instead of silently publishing fake certainty.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add LiDAR-IMU SLAM backbone skeleton"
