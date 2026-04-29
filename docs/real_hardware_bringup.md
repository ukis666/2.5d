# Real Hardware Bringup Skeleton

This repository is still Gazebo-validated first. The real hardware launch is a
conservative skeleton for Raspberry Pi 5 bringup and has not been validated on a
physical robot in this repository.

Any real-hardware report must be separated from the Gazebo/oracle/synthetic
YOLO results in this repository. The monocular camera supplies semantic labels
and image angles, not metric depth; the 2D LiDAR supplies planar range and the
SLAM anchor, not dense 3D geometry.

## Required Physical Sensors

- Raspberry Pi 5 running ROS 2 Jazzy.
- Raspberry Pi Camera Module 3, exposed through a ROS camera driver such as
  `camera_ros` or a libcamera ROS bridge.
- A1M8-style 2D LiDAR, expected to publish `sensor_msgs/msg/LaserScan`.
- An IMU with usable gyro Z data, expected to publish `sensor_msgs/msg/Imu`.
- A mechanically rigid mount so LiDAR, IMU, and camera extrinsics remain fixed.

`real_robot.launch.py` does not start external sensor driver packages yet. Start
the physical drivers separately, or wire them into this launch only after the
driver package and exact executable are present in the workspace or system
install.

## Expected Topics

```text
/scan                         sensor_msgs/msg/LaserScan       frame_id=laser_frame
/imu/data                     sensor_msgs/msg/Imu             frame_id=imu_link
/camera/image_raw             sensor_msgs/msg/Image           frame_id=camera_optical_frame
/camera/camera_info           sensor_msgs/msg/CameraInfo      frame_id=camera_optical_frame
/tf                           tf2_msgs/msg/TFMessage
/tf_static                    tf2_msgs/msg/TFMessage
```

Approximate target rates are documented in
`ros2_ws/src/monolidar_25d_bringup/config/real_robot/rpi5_a1m8_camera3.yaml`:
LiDAR 10 Hz, IMU 100 Hz, and camera 30 Hz. Treat these as expected contracts,
not measured performance.

## Launch Skeleton

After building and sourcing the workspace:

```bash
ros2 launch monolidar_25d_bringup real_robot.launch.py --show-args
```

Live hardware skeleton with no detector:

```bash
ros2 launch monolidar_25d_bringup real_robot.launch.py \
  lidar_driver:=placeholder \
  camera_driver:=placeholder \
  imu_driver:=placeholder \
  detector_mode:=none \
  slam_mode:=lidar_imu \
  use_sim_time:=false
```

YOLO mode is opt-in and still camera-only:

```bash
ros2 launch monolidar_25d_bringup real_robot.launch.py \
  detector_mode:=yolo use_sim_time:=false
```

Only use YOLO mode after the ONNX model path, dependencies, and CameraInfo are
configured. The launch still does not consume Gazebo ground truth.

## TF Calibration Checklist

Verify the documented tree:

```text
map -> odom -> base_footprint -> base_link
base_link -> laser_frame
base_link -> imu_link
base_link -> camera_link -> camera_optical_frame
```

Before collecting results:

- Measure `base_link -> laser_frame` translation and yaw.
- Measure `base_link -> imu_link` translation and orientation.
- Measure `base_link -> camera_link` translation and orientation.
- Confirm `camera_optical_frame` follows the ROS optical convention.
- Confirm `/camera/camera_info` intrinsics match the active Camera Module 3
  resolution and lens mode.
- Check LiDAR left/right angle sign against image horizontal angle sign.
- Estimate or bound camera-LiDAR and IMU-LiDAR timestamp offset.
- Keep `allow_tf_fallback:=false` for hardware calibration checks unless
  explicitly debugging missing TF.

Useful checks:

```bash
ros2 run tf2_ros tf2_echo base_link laser_frame
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 run tf2_ros tf2_echo camera_link camera_optical_frame
ros2 topic hz /scan
ros2 topic hz /imu/data
ros2 topic hz /camera/image_raw
ros2 topic hz /camera/camera_info
```

## Collect The First Bag

Start the physical sensor drivers in one terminal. In a second terminal, start
the skeleton without detector output:

```bash
ros2 launch monolidar_25d_bringup real_robot.launch.py \
  detector_mode:=none use_sim_time:=false
```

Record the raw sensor, TF, SLAM, and diagnostic topics:

```bash
mkdir -p bags
ros2 bag record --storage mcap -o bags/real_first_rpi5_a1m8_camera3 \
  /scan \
  /imu/data \
  /camera/image_raw \
  /camera/camera_info \
  /tf \
  /tf_static \
  /odom \
  /map \
  /diagnostics
```

For the first bag, move slowly in an uncluttered room and include a short static
period at the beginning so the gyro bias estimate has stationary samples.

## Replay Through The Semantic Pipeline

Replay with simulated time from the bag:

```bash
ros2 bag play bags/real_first_rpi5_a1m8_camera3 --clock
```

In another terminal, recompute the SLAM and semantic pipeline from bagged
sensors. Disable nominal URDF TF publication if `/tf_static` is already in the
bag:

```bash
ros2 launch monolidar_25d_bringup real_robot.launch.py \
  use_sim_time:=true \
  detector_mode:=yolo \
  slam_mode:=lidar_imu \
  publish_robot_description:=false \
  lidar_driver:=placeholder \
  camera_driver:=placeholder \
  imu_driver:=placeholder
```

If the bag already contains `/detections`, use `detector_mode:=none` and replay
those detections from the bag instead of starting YOLO.

## Not Yet Validated

- Raspberry Pi 5 runtime load, thermals, and sustained sensor bandwidth.
- A1M8 driver executable, serial permissions, and frame ID behavior.
- Camera Module 3 ROS driver mode, intrinsics, timestamps, and optical frame.
- Physical IMU orientation, gyro Z sign, bias stability, and timestamp behavior.
- Real-world YOLO model accuracy or throughput.
- End-to-end real hardware SLAM, fusion, memory, and renderer quality.

Any hardware report must clearly separate these unvalidated items from the
Gazebo validation already present in the repository.

## Minimum Evidence For A Hardware Claim

Before claiming hardware performance, record and archive:

- The exact sensor models, driver versions, launch arguments, and frame IDs.
- Static extrinsics and CameraInfo used for the run.
- A raw bag containing `/scan`, `/imu/data`, `/camera/image_raw`,
  `/camera/camera_info`, `/tf`, and `/tf_static`.
- The detector model provenance, including whether any synthetic Gazebo labels
  were used.
- A held-out evaluation source for real detections and semantic objects, or a
  clear statement that no real-world accuracy metric is available.
- Runtime CPU, memory, and rate measurements collected on the target machine.

Without these items, the hardware launch remains a bringup skeleton and should
not be cited as a validated deployment.
