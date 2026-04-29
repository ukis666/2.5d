PROMPT 2 — Oracle detector: ground truth sadece geometri doğrulama için

Bu sprint final detector değil. Sadece fusion matematiğini görüntü algılama hatasından ayırmak için.

You are working in:

/home/uki/Masaüstü/2.5d

Implement a simulation-only oracle detector for controlled geometry validation.

Context:
The academic pipeline requires:
Detection D_j = (u1, v1, u2, v2, class_name, score, optional mask)
Then semantic_fusion_node converts bbox/mask to LiDAR sector, robust range, and z_min/z_max.

Purpose of this sprint:
Implement oracle_detector_node only as a simulation/debug tool. It may use known object poses or model descriptors from the controlled world, but it must be clearly documented that it is NOT the final detector and not used for final mapping claims.

Do NOT implement final YOLO.
Do NOT implement SLAM.
Do NOT use oracle output to directly create semantic objects.
Oracle must publish /detections only.

Required behavior:
- Node name: oracle_detector_node
- Package: monolidar_25d_perception
- Publish: /detections using monolidar_25d_msgs/Detection2DArray
- Subscribe:
  - /camera/camera_info
  - /tf
  - optionally any simulation object description source if already available or easy to implement
- If direct Gazebo model ground truth subscription is difficult, implement a controlled-world configuration file listing known objects:
  class_name, size_xyz, pose_in_map, dynamic flag
  and project their 3D box corners into camera frame using TF and CameraInfo.
- Projection must use camera_optical_frame convention.
- Only publish detections if object is in front of camera and projected bbox overlaps the image.
- Clamp bbox to image boundaries.
- score should be high, e.g. 0.99, because this is oracle.
- header.stamp must use current ROS time or camera_info stamp.
- class names should match later fusion class policies:
  wall, low_wall, table, box, cabinet, door, dynamic_person, etc.
- Add debug visualization topic if cheap:
  /debug/oracle_detection_markers or image-independent marker boxes.

Required projection:
For each 3D box corner P_M:
1. transform P_M to camera_optical_frame
2. accept only Z_C > epsilon
3. project:
   u = fx * X_C / Z_C + cx
   v = fy * Y_C / Z_C + cy
4. bbox:
   u1=min(u), u2=max(u), v1=min(v), v2=max(v)

Important:
- Keep ground truth/oracle strictly separated from semantic_fusion_node and semantic_memory_node.
- final mapping nodes must only see /detections, not object ground truth.
- README must state oracle mode is for isolating geometry/fusion errors.

Launch:
- Add oracle_detection.launch.py if missing.
- full_sim.launch.py detector_mode:=oracle should start oracle_detector_node.
- detector_mode:=dummy may still exist.
- detector_mode:=none should allow no detector.

Acceptance:
1. Build passes.
2. Run:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
3. Verify:
   ros2 topic echo /detections --once
4. /detections should contain at least one object visible in the camera.
5. Changing robot view should change detections as objects enter/leave FOV.
6. No semantic object should be created directly by oracle; only /detections is published.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add oracle detector for controlled fusion validation"
