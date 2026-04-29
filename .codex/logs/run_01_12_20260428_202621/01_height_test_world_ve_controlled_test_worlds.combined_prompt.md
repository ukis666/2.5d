# CODEx AUTOMATION PREAMBLE

You are running in non-interactive automation mode.

Hard rules:
- Do not ask the user to choose between alternatives.
- Do not stop for clarification.
- Do not present numbered choices and wait for input.
- If several approaches are valid, choose the safest buildable approach for the existing ROS 2 Jazzy codebase.
- Preserve existing behavior unless the sprint explicitly requires changing it.
- Do not implement unrelated features.
- Do not use Gazebo ground truth inside mapping, fusion, memory, or renderer nodes.
- Simulation-only oracle/debug nodes must be explicitly documented as such.
- Prefer small, testable changes over broad rewrites.
- After implementation, run the acceptance checks that are possible in the local environment.
- If a command cannot run because of a missing dependency or environment limitation, document the exact error and continue with static validation where possible.
- At the end, summarize every file changed and why.
- If all acceptance checks pass, create the exact git commit requested in the sprint prompt.
- If acceptance checks fail, do not create the final sprint commit; leave a clear blocking report in `.codex/logs/`.

Repository:
`/home/uki/Masaüstü/2.5d`

ROS workspace:
`/home/uki/Masaüstü/2.5d/ros2_ws`

Build baseline command:
```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/Masaüstü/2.5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```



Additional non-interactive execution rules:
- Do not ask the user to choose between alternatives.
- Do not stop for clarification.
- Make the best engineering decision yourself and proceed.
- If information is missing, make a reasonable assumption, document it, and continue.
- Do not present numbered options to the user.
- Implement, build, test, and summarize changed files.
- Keep ROS 2 Jazzy compatibility.
- Prefer C++ for core ROS 2 nodes.
- Python is acceptable for simulation-only detector/oracle/helper nodes.
- Do not use global pip.
- Do not rewrite the whole repository.
- Do not remove existing working launch flow.
- Do not fake final research results.
- Ground truth is allowed only in evaluation nodes or explicit oracle debug mode.
- Every sprint must end with colcon build if feasible.
- Every scientific module must expose debug topics or diagnostics.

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
