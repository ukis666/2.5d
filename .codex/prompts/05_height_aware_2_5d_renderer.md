PROMPT 5 — Height-aware 2.5D renderer

Bu sprint, senin görselde beklediğin “kısa duvar kısa görünsün” davranışını üretir.

You are working in:

/home/uki/Masaüstü/2.5d

Implement a height-aware semantic 2.5D renderer.

Current problem:
The existing LiDAR extrusion mapper draws fixed-height vertical columns from LiDAR endpoints. It does not react when camera sees a shorter wall/object because it does not consume semantic observations or semantic memory.

Goal:
Keep the existing fixed-height mapper as baseline/debug, but add a new semantic height-aware renderer that uses /semantic_objects or /semantic_observations to publish variable-height 2.5D output.

Do NOT remove the existing fixed-height baseline.
Do NOT implement SLAM in this sprint.
Do NOT use Gazebo ground truth.

Required outputs:
- /map_25d_baseline_points
- /map_25d_baseline_markers
  These are LiDAR-only, fixed-height baseline/debug outputs.

- /semantic_25d_points
- /semantic_25d_markers
  These are camera-conditioned height-aware outputs.

Inputs for height-aware renderer:
- /semantic_objects preferred
- optionally /semantic_observations for debug mode
- /scan may be used only to provide geometric support/footprint if needed
- /tf

Required behavior:
1. Existing fixed-height scan extrusion should be renamed or documented as baseline.
   If renaming topics breaks launch, provide backward-compatible aliases or document clearly.

2. New renderer node:
   name: semantic_25d_renderer_node
   package: monolidar_25d_memory or monolidar_25d_slam, choose the cleanest package
   subscribe:
     /semantic_objects
   publish:
     /semantic_25d_markers
     /semantic_25d_points

3. For each SemanticObject:
   - use position_map.x/y
   - use z_min/z_max
   - create vertical marker or box marker
   - create point cloud column or sparse box surface points
   - class text marker
   - marker.header.frame_id = map
   - pointcloud.header.frame_id = map

4. Height must actually reflect z_min/z_max:
   - short wall/object produces short marker
   - tall wall/object produces taller marker

5. Use confidence:
   - low confidence may produce thinner/smaller marker or lower alpha
   - but make it visible enough for RViz validation

6. Use persistent/dynamic flags:
   - dynamic objects should be in separate namespace
   - persistent static objects should be in another namespace

7. Optional but useful:
   - create a footprint disk/box around object center based on class size parameter
   - class_size_xy defaults in YAML

8. RViz config:
   Update semantic_25d.rviz to include:
   - /map_25d_baseline_markers
   - /semantic_25d_markers
   - /semantic_25d_points
   - keep /semantic_markers if existing memory node publishes it
   - make semantic outputs enabled by default

9. Launch:
   full_sim.launch.py should start height-aware renderer by default when semantic pipeline is enabled.
   If geometry_25d.launch.py exists, update it to separate:
   - baseline mapper
   - semantic renderer

Acceptance:
1. Build passes.
2. Run:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test detector_mode:=oracle use_sim_time:=true rviz:=true
3. Verify:
   ros2 topic echo /semantic_objects --once
   ros2 topic echo /semantic_25d_markers --once
   ros2 topic echo /semantic_25d_points --once
4. In RViz:
   - fixed-height baseline remains fixed
   - semantic_25d output changes height according to semantic z_min/z_max
5. For short wall/object in height_test:
   semantic marker is shorter than tall wall/object.
6. If semantic_objects are absent, renderer should not fake final output. It may publish empty marker cleanup messages.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add height-aware semantic 2.5D renderer"
