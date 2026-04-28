# MonoLiDAR 2.5D ROS 2 Workspace

ROS 2 Jazzy workspace skeleton for a semantic 2.5D indoor mapping system using one monocular camera, one IMU, and one 2D LiDAR.

The current simulation bringup is pre-SLAM. `full_sim.launch.py` publishes a documented temporary identity `map -> odom` static transform so RViz can use `map` as its fixed frame. Disable it with `pre_slam_static_map_tf:=false` once a real SLAM node owns `map -> odom`.

## Clean Build

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/Masaüstü/2.5d/ros2_ws
rm -rf build install log
colcon build --symlink-install
source install/setup.bash
```

## Launch Full Simulation

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/Masaüstü/2.5d/ros2_ws
source install/setup.bash
ros2 launch monolidar_25d_bringup full_sim.launch.py use_sim_time:=true rviz:=true
```

Useful launch arguments:

```bash
world:=/absolute/path/to/world.sdf
detector_mode:=dummy
rviz:=true
pre_slam_static_map_tf:=true
```

Gazebo publishes the simulated sensor data. `monolidar_25d_bringup/config/gz_bridge.yaml` applies supported bridge-level frame overrides for `/scan`, `/imu/data`, `/camera/image_raw`, and `/camera/camera_info` so no relay nodes are needed.

`detector_mode:=dummy` is a pre-SLAM visualization smoke test only. It publishes a centered synthetic detection for the green box in front of the robot so the LiDAR-sector fusion and semantic memory marker path can be checked in RViz; it is not a final detector, SLAM result, or research metric source.

## Verify Topics

Run these in another terminal after the launch is up:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/Masaüstü/2.5d/ros2_ws
source install/setup.bash
ros2 topic list | sort
```

Expected core topics include:

```text
/camera/camera_info
/camera/image_raw
/clock
/detections
/imu/data
/scan
/semantic_markers
/semantic_objects
/semantic_observations
/tf
/tf_static
```

## Verify Frame IDs

```bash
ros2 topic echo /scan --once | grep frame_id
ros2 topic echo /imu/data --once | grep frame_id
ros2 topic echo /camera/image_raw --once | grep frame_id
ros2 topic echo /camera/camera_info --once | grep frame_id
```

Expected:

```text
frame_id: laser_frame
frame_id: imu_link
frame_id: camera_optical_frame
frame_id: camera_optical_frame
```

## Verify TF

```bash
ros2 run tf2_ros tf2_echo map laser_frame
ros2 run tf2_ros tf2_echo map imu_link
ros2 run tf2_ros tf2_echo map camera_optical_frame
```

Each command should print transforms instead of invalid frame errors. The intended pre-SLAM chain is:

```text
map -> odom -> base_footprint -> base_link -> laser_frame
map -> odom -> base_footprint -> base_link -> imu_link
map -> odom -> base_footprint -> base_link -> camera_link -> camera_optical_frame
```

## Open RViz Manually

If RViz was not launched:

```bash
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix monolidar_25d_bringup)/share/monolidar_25d_bringup/rviz/semantic_25d.rviz --ros-args -p use_sim_time:=true
```

The RViz fixed frame is `map`. The map display is included but disabled by default because SLAM is not implemented yet.
