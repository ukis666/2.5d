PROMPT 7 — Rosbag record/replay ve reproducibility

Artık demo değil, deney pipeline’ı kuruyoruz.

You are working in:

/home/uki/Masaüstü/2.5d

Implement reproducible rosbag record/replay support for semantic 2.5D experiments.

Goal:
Every experiment should be recordable and replayable so ablation tests run on identical data.

Do NOT implement new algorithms in this sprint.
Focus on launch files, scripts, documentation, and topic lists.

Required:
1. Add launch:
   monolidar_25d_bringup/launch/bag_record.launch.py

2. It should record:
   /clock
   /tf
   /tf_static
   /scan
   /imu/data
   /camera/image_raw
   /camera/camera_info
   /detections
   /semantic_observations
   /semantic_objects
   /semantic_markers
   /map_25d_baseline_points
   /map_25d_baseline_markers
   /semantic_25d_points
   /semantic_25d_markers
   /map
   /odom
   /diagnostics
   /sim/ground_truth/robot if exists
   /sim/ground_truth/objects if exists

3. Add script:
   scripts/run_record_height_test.sh
   It should:
   - source ROS
   - source workspace
   - launch full_sim with height_test
   - document how to start recording
   It does not need to automate everything if that is fragile.

4. Add replay instructions:
   ros2 bag play <bag> --clock
   then launch semantic pipeline with use_sim_time:=true

5. Add README section:
   "Dataset recording and offline replay"

6. Ensure .gitignore ignores:
   bags/
   *.db3
   *.mcap
   rosbag2_*/

Acceptance:
1. Build passes.
2. User can run:
   ros2 launch monolidar_25d_bringup bag_record.launch.py output:=bags/height_test_oracle_01
3. ros2 bag info shows the expected topics.
4. README documents exact offline replay commands.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add rosbag recording and replay workflow"
