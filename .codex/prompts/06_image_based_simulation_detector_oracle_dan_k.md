PROMPT 6 — Image-based simulation detector, oracle’dan çıkış

Oracle sadece geometriyi doğrular. Gerçek görüntü tabanlı ama basit bir detector da gerekiyor.

You are working in:

/home/uki/Masaüstü/2.5d

Implement a simulation image-based detector for controlled worlds.

Context:
oracle_detector_node is useful for isolating geometry/fusion errors, but final pipeline must also demonstrate that detections can come from camera images without ground truth.

Goal:
Add a simulation-only image detector that uses deterministic image processing on /camera/image_raw to detect colored objects/surfaces in controlled Gazebo worlds.

Do NOT implement YOLO in this sprint.
Do NOT use Gazebo ground truth.
Do NOT remove oracle detector.
Do NOT create semantic observations directly.
Detector must only publish /detections.

Node:
- package: monolidar_25d_perception
- executable: color_surface_detector_node.py or .cpp, whichever is lower-cost and buildable
- node name: color_surface_detector_node

Inputs:
- /camera/image_raw
- /camera/camera_info

Output:
- /detections : Detection2DArray

Required behavior:
1. Detect colored objects/surfaces in height_test.world and furniture_room.world.
2. Use HSV/RGB threshold ranges from YAML:
   monolidar_25d_bringup/config/color_detector.yaml
3. For each color class:
   - threshold image
   - morphological open/close if easy
   - find connected components/contours
   - reject area < tau_area_min
   - compute bbox u1,v1,u2,v2
   - publish class_name, score, bbox
4. The bbox vertical extent must reflect visible object/surface height:
   if wall/object appears shorter in image, v_top/v_bottom changes accordingly.
5. Publish debug image if easy:
   /debug/color_detector_image
6. Detector mode:
   full_sim.launch.py detector_mode:=color should start this node.
   detector_mode:=oracle should start oracle.
   detector_mode:=dummy may remain.
   detector_mode:=none should disable detector.
7. Document:
   - this is simulation-only
   - not final YOLO
   - used to validate image-driven pipeline without ground truth

Acceptance:
1. Build passes.
2. Run:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=color use_sim_time:=true rviz:=true
3. Verify:
   ros2 topic echo /detections --once
   ros2 topic echo /semantic_observations --once
   ros2 topic echo /semantic_objects --once
   ros2 topic echo /semantic_25d_markers --once
4. Changing visible object/wall height in the world should change detection bbox vertical extent and therefore z_min/z_max.
5. No Gazebo ground truth is used.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add image-based color detector for simulation"
