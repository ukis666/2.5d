# PROMPT 0 — Repository audit + AGENTS/README contract

You are working in:

/home/uki/Masaüstü/2.5d

Perform a repository audit before implementing feature sprints.

Purpose:
Create a stable contract for the following semantic 2.5D work so later prompts do not drift, ask unnecessary questions, or use ground truth in the wrong nodes.

Do NOT implement SLAM in this sprint.
Do NOT implement semantic fusion in this sprint.
Do NOT implement detector nodes in this sprint unless only documenting existing code.
Focus on repository structure, package map, contracts, and build verification.

Required work:
1. Inspect the repository structure:
   - ROS 2 packages
   - message packages
   - launch files
   - config files
   - worlds/models packages
   - existing mapper/fusion/memory/perception nodes
   - RViz configs
   - scripts
   - README/docs

2. Create or update AGENTS.md at repository root.
   If AGENTS.md already exists, merge without deleting useful project-specific instructions.

AGENTS.md must state:
- Use ROS 2 Jazzy.
- Prefer minimal, buildable, testable changes.
- Do not ask the user to choose; make the best engineering decision and proceed.
- Do not use Gazebo ground truth inside semantic_fusion_node, semantic_memory_node, renderer, or mapping nodes.
- Oracle detector may use simulation ground truth/config only for validation and must publish only /detections.
- Mapping/fusion/memory nodes must consume normal ROS topics only.
- Keep fixed-height LiDAR extrusion as baseline/debug.
- Preserve existing /scan, /imu/data, /camera topics.
- Run colcon build after meaningful code changes.
- Do not push to remote.
- Do not introduce heavy external assets or dependencies unless documented.

3. Create docs/repository_audit.md.
   Include:
   - package map
   - important nodes and executables
   - current topics
   - frame tree assumptions
   - launch entry points
   - current baseline mapper behavior
   - current limitations relevant to camera-conditioned height
   - risks before implementing the sprint chain

4. Create .codex/PROJECT_CONTRACT.md.
   Include:
   - sprint order
   - what is allowed in each sprint
   - what is forbidden before semantic fusion is validated
   - definition of success for the critical first three sprints:
     height_test.world -> oracle_detector_node -> semantic_fusion_node

5. Check build:
   source /opt/ros/jazzy/setup.bash
   cd /home/uki/Masaüstü/2.5d/ros2_ws
   colcon build --symlink-install

6. If build fails:
   - do not perform unrelated fixes
   - document exact failure in docs/repository_audit.md
   - fix only trivial packaging/doc issues if safe

Acceptance:
1. docs/repository_audit.md exists.
2. AGENTS.md exists or is updated.
3. .codex/PROJECT_CONTRACT.md exists.
4. Build status is documented.
5. No algorithmic behavior is changed.

Summarize every file changed and why.

Commit mesajı:

git commit -m "chore: add repository audit and Codex project contract"
