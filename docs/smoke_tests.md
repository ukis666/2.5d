# Gazebo Semantic Pipeline Smoke Tests

This smoke harness starts the existing `full_sim.launch.py`, waits for the
expected ROS topics, captures one message from each required topic when
available, and writes logs under `.codex/logs/smoke/<timestamp>/`.

The harness does not change fusion, memory, or rendering math. `oracle` remains
simulation/debug only, and `color` is the deterministic image-only controlled
world detector.

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /home/uki/codex_ws/2_5d/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

The smoke script can also build first:

```bash
cd /home/uki/codex_ws/2_5d
bash scripts/smoke_gazebo_semantic_pipeline.sh --build true --world height_test --detector oracle --slam pre_slam --rviz false --duration-sec 20
```

## Required Academic Smoke Runs

```bash
cd /home/uki/codex_ws/2_5d
bash scripts/smoke_gazebo_semantic_pipeline.sh --world height_test --detector oracle --slam pre_slam --rviz false --duration-sec 20
bash scripts/smoke_gazebo_semantic_pipeline.sh --world height_test --detector color --slam pre_slam --rviz false --duration-sec 20
```

## Options

```text
--world empty_room|height_test|furniture_room|dynamic_room|stress_sync
--detector oracle|color|dummy|none
--slam pre_slam|lidar_imu
--rviz true|false
--duration-sec N
--build true|false
```

Always checked:

```text
/clock
/tf
/tf_static
/scan
/imu/data
/camera/image_raw
/camera/camera_info
```

When `--detector` is not `none`, `/detections` is also checked.

When `--detector` is `oracle` or `color`, these semantic outputs are also
checked:

```text
/semantic_observations
/semantic_objects
/semantic_markers
/semantic_25d_markers
/semantic_25d_points
```

## Logs

Each run creates:

```text
.codex/logs/smoke/<timestamp>/smoke.log
.codex/logs/smoke/<timestamp>/full_sim.launch.log
.codex/logs/smoke/<timestamp>/topic_wait.log
.codex/logs/smoke/<timestamp>/echo/*.txt
```

Missing required topics make the script fail explicitly. Missing one-message
captures are warnings because some debug or semantic topics can be present but
quiet depending on detector output and scene visibility.
