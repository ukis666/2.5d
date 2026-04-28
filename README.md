# MonoLiDAR 2.5D ROS 2 Workspace

ROS 2 Jazzy workspace skeleton for a semantic 2.5D indoor mapping system using one monocular camera, one IMU, and one 2D LiDAR.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

The initial skeleton intentionally does not implement SLAM, perception, fusion, semantic memory, Gazebo worlds, or evaluation logic.
