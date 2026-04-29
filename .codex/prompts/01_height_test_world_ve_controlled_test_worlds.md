PROMPT 1 — height_test.world ve controlled test worlds

Bunu ikinci ver. Amacımız, “duvar yüksekliği değişince semantic 2.5D değişiyor mu?” testini zorunlu hale getirmek.

You are working in:

/home/uki/Masaüstü/2.5d

Implement controlled Gazebo test worlds for academic validation.

Current state:
The simulation works, but the existing world is not sufficient for validating camera-conditioned 2.5D mapping. We need controlled worlds where each algorithmic block can be tested separately.

Do NOT implement SLAM in this sprint.
Do NOT implement semantic fusion in this sprint unless a tiny launch/config change is required.
Focus on worlds, models, launch arguments, and documentation.

Required worlds:
1. empty_room.world
   Purpose:
   - Basic LiDAR, TF, scan, camera, IMU validation.
   - Four walls, floor, optional ceiling.
   - Simple geometry.

2. height_test.world
   Purpose:
   - Main validation world for camera-conditioned z_min/z_max.
   Must contain:
   - a short wall/block around 0.5 m height
   - a medium wall/block around 1.2 m height
   - a tall wall/full wall around 2.2–2.4 m height
   - a table-like ground-contact object
   - a box-like ground-contact object
   - clear colors/materials so a simple image detector can segment them
   - all main objects initially visible or reachable by rotating the robot

3. furniture_room.world
   Purpose:
   - bbox-sector fusion, robust range, semantic memory.
   Must contain:
   - table
   - chair-like block
   - cabinet
   - door/wall surface

4. dynamic_room.world
   Purpose:
   - dynamic object handling.
   Must include at least one moving object/person-like simple model if supported; otherwise document a placeholder.

5. stress_sync.world
   Purpose:
   - fast yaw and time-gating/de-skew tests.
   Can be simple but must support robot rotation and nearby walls/objects.

Requirements:
- Put worlds under monolidar_25d_worlds/worlds.
- Put reusable models under monolidar_25d_worlds/models if appropriate.
- Do not depend on external assets that are not installed by default unless documented.
- Add semantic labels in model names/material names where useful, but do not feed these labels to final mapping nodes.
- It is okay for oracle detector/evaluation to use known model names later.
- Use simple boxes/primitives to keep runtime lightweight.
- Ensure worlds install correctly through CMake/package rules.
- Update full_sim.launch.py or sim_world.launch.py so the world argument can choose:
  empty_room
  height_test
  furniture_room
  dynamic_room
  stress_sync
  while preserving current default behavior.
- Update README with world descriptions and purpose.

Acceptance tests:
1. Build must pass:
   source /opt/ros/jazzy/setup.bash
   cd /home/uki/Masaüstü/2.5d/ros2_ws
   colcon build --symlink-install
   source install/setup.bash

2. User should be able to run:
   ros2 launch monolidar_25d_bringup full_sim.launch.py world:=height_test use_sim_time:=true rviz:=true

3. In RViz:
   - camera image must show test objects when robot faces them
   - LiDAR scan must show their horizontal geometry
   - TF must remain valid

4. Do not break existing /scan, /imu/data, /camera topics.

Summarize every file changed and why.

Commit mesajı:

git commit -m "feat: add controlled Gazebo worlds for 2.5D validation"
