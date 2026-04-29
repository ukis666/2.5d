# AGENTS.md template for this repository

- Use ROS 2 Jazzy.
- Prefer minimal, buildable, testable changes.
- Do not ask the user to choose between alternatives; make the best engineering decision and proceed.
- Do not use Gazebo ground truth inside semantic_fusion_node, semantic_memory_node, renderer, mapper, or SLAM nodes.
- Oracle detector may use simulation/config ground truth only as a validation/debug source and must publish only `/detections`.
- Keep fixed-height LiDAR extrusion as baseline/debug.
- Preserve existing `/scan`, `/imu/data`, `/camera/image_raw`, and `/camera/camera_info` contracts unless explicitly changed.
- Run `colcon build --symlink-install` after meaningful code changes.
- Do not push to remote.
